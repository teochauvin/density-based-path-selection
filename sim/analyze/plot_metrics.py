
import pandas as pd
import matplotlib.pyplot as plt
import seaborn as sns 
import matplotlib.colors as mcolors
import math
import numpy as np 
from scipy import stats # Still required to get the critical t-value

def plot_boxplot_metrics_2d_bis(
    metric_files: list[str],
    labels: list[str],
    metric_of_interest: list[str],
    name: str = "default",
    save: bool = False
):
    """
    Plot metrics from multiple CSV files as individual boxplots per metric.
    Each metric gets a subplot, and each label/file gets its own box.

    Parameters
    ----------
    metric_files : list[str]
        Paths (without .csv extension) of metric CSV files
    labels : list[str]
        Labels corresponding to files
    metric_of_interest : list[str]
        Metrics to plot
    name : str
        Saved output name
    save : bool
        Save figure automatically
    """

    ALGO_LINE_STYLES = {
        'avocado': '-',   # Solid line
        'rvo': '--',  # Dashed line
        }

    METHOD_MARKERS = {
        'lp': 'o',   # Circle marker
        'sp': 's',   # Square marker
        'pathlength': '^',   # Triangle up marker
        'uniform': 'D',   # Diamond marker
        }

    dfs = [pd.read_csv(f"{file}.csv") for file in metric_files]

    id_cols = ["mission", "iteration"]
    metrics = [col for col in dfs[0].columns if col not in id_cols and col in metric_of_interest]

    # Build long-form dataframe
    long_data = []
    for df, label in zip(dfs, labels):
        for metric in metrics:
            vals = df[metric].dropna().astype(float)
            long_data.append(pd.DataFrame({
                "Metric": metric,
                "Value": vals,
                "Label": label,
                "Flow_density": df["flow_density"]
            }))

    for metric in metrics:
        plt.figure(figsize=(8, 8))
        
        # Consolidate the data outside the inner loop (good practice)
        plot_df_all = pd.concat(long_data, ignore_index=True)
        
        for label in labels: 

            algo, method = label.split("_")

            line_style = ALGO_LINE_STYLES.get(algo, '-') 
            marker = METHOD_MARKERS.get(method, '+')
            
            plot_df = plot_df_all[plot_df_all['Label'] == label]
            plot_df = plot_df[plot_df['Metric'] == metric]
            
            # --- PANDAS NATIVE AGGREGATION ---
            # Use the built-in 'sem' string for Standard Error of the Mean (SEM)
            grouped = plot_df.groupby(["Flow_density"])["Value"].agg(
                mean="mean", 
                sem="sem",
                count="count" # Need the count (n) to get degrees of freedom (n-1)
            ).reset_index()
            
            # --- CRITICAL T-VALUE & MARGIN OF ERROR CALCULATION ---
            
            # Calculate Degrees of Freedom: df = n - 1
            df = grouped["count"] - 1

            # Calculate the Critical T-Value (t*) for each group
            # stats.t.ppf(0.975, df) finds the t-value for a 95% CI
            critical_t = stats.t.ppf(0.975, df.clip(lower=1)) # clip(lower=1) prevents error if n=1 (df=0)
            
            # Calculate Margin of Error (ME = t* * SEM)
            margin_error = critical_t * grouped["sem"]

            # Calculate the CI bounds
            ci_lower = grouped["mean"] - margin_error
            ci_upper = grouped["mean"] + margin_error
            
            # Sort x-axis unique values
            x = grouped["Flow_density"]
            
            # Plot the mean line
            plt.plot(x, grouped["mean"], marker=marker, label=f"{label}", linestyle=line_style) 
            
            # Plot the 95% Confidence Interval as the shaded region
            plt.fill_between(x, ci_lower, ci_upper, alpha=0.15) 

        plt.xlabel(r"$\lambda$ flow density")
        plt.ylabel(f"{metric}")
        plt.title(f"{metric} vs. flow density (95% CI)")
        plt.legend()
        plt.tight_layout()
        plt.savefig(f"{metric}_cumulative_results_ci")
        plt.show()

    plt.tight_layout()

    if save:
        plt.savefig(f"out/img/result-{name}.png")

    plt.show()

def plot_boxplot_metrics_2d(metric_files:list[str], labels:list[str], metric_of_interest:list[str], name:str="default", save:bool=False):
    """
    PLot the metric file (barplot) 

    Parameter:
    ----------
    metric_files: List[str] 
        the different metric files to aggregate 
    labels: List[str]
        The associated label of each metric file 
    metric_of_interest: Lest[str]
        The metrics to actually plot
    name: str
        The name of the saved plot 
    save: bool 
        True to save the plot automatically
    """

    dfs = [pd.read_csv(f"{file}.csv") for file in metric_files]

    id_cols = ["mission", "iteration"]
    metrics = [col for col in dfs[0].columns if col not in id_cols and col in metric_of_interest]
    colors = list(mcolors.TABLEAU_COLORS.values())

    # Create long-form dataframe
    long_data = []
    for df, label in zip(dfs, labels):
        for metric in metrics:
            vals = df[metric].dropna().astype(float)
            long_data.append(pd.DataFrame({
                'Metric': metric,
                'Value': vals,
                'Label': label
            }))
    plot_df = pd.concat(long_data, ignore_index=True)

    # Set up figure
    n_metrics = len(metrics)
    N_FIG_PER_ROW = 3
    N_ROW = math.ceil(n_metrics / N_FIG_PER_ROW)
    fig, axes = plt.subplots(N_ROW, N_FIG_PER_ROW, figsize=(3 * N_FIG_PER_ROW, 4 * N_ROW), sharey=False)

    # Normalize to a flat list of Axes
    if isinstance(axes, np.ndarray):
        axes = axes.flatten().tolist()
    else:
        axes = [axes]

    for idx, metric in enumerate(metrics):
        ax = axes[idx]
        sub_df = plot_df[plot_df['Metric'] == metric]

        # Check if the metric is boolean (contains only 0s and 1s)
        unique_vals = sub_df["Value"].dropna().unique()
        is_boolean = set(unique_vals).issubset({0, 1})

        if is_boolean:
            # Use barplot to show proportion of 1s (success rate etc.)
            sns.barplot(data=sub_df, x="Label", y="Value", ax=ax, palette=colors, estimator="mean", ci=95)
            ax.set_ylabel("Proportion")
        else:
            # Use boxplot for continuous values
            sns.boxplot(data=sub_df, x="Label", y="Value", ax=ax, palette=colors, width=0.5)

        ax.set_title(metric)
        ax.set_xlabel("")
        ax.grid(True, axis='y')
        ax.tick_params(axis='x', rotation=45)

    plt.tight_layout()
    if save: 
        plt.savefig(f"out/img/result-{name}.png")
    plt.show()

def plot_metric(simulation_file_path:str, metric_name_x:str, metric_name_y:str, save:bool=True): 
    """
    Plot a given metric. 
    """

    df = pd.read_csv(f"{simulation_file_path}.csv", encoding_errors='replace')

    grouped = (
    df.groupby(["iteration"])[metric_name_y]
      .agg(["mean", "std"])
      .reset_index()
    )

    x = df[metric_name_x].unique() 

    plt.figure(figsize=(8,8)) 

    plt.plot(x, grouped["mean"], marker="+", color="blue", label=r"$\lambda = ?$") 
    plt.fill_between(x, grouped["mean"] - grouped["std"],grouped["mean"] + grouped["std"], color='blue', alpha=0.2, label='Uncertainty')

    plt.xlabel(r"$\tau$ (seconds)")
    plt.ylabel(f"{metric_name_y}")
    plt.legend()

    if save: plt.savefig(f"{metric_name_x}x{metric_name_y}")
    plt.show()

def compare_simulations(simulation_file_paths:list[str], metric_name_x:str, metric_name_y:str, save:bool=True): 
    """
    Compare metrics of different simulations 
    """
    dfs = [pd.read_csv(f"{sim_path}.csv", encoding_errors='replace') for sim_path in simulation_file_paths]

    plt.figure(figsize=(8,8)) 

    for k,df in enumerate(dfs):
         
        grouped = (
        df.groupby(["iteration"])[metric_name_y]
        .agg(["mean", "std"])
        .reset_index()
        )

        x = df[metric_name_x].unique() 

        plt.plot(x, grouped["mean"], marker="+", label=f"{round((k+1)*0.8,2)}") 
        plt.fill_between(x, grouped["mean"] - grouped["std"],grouped["mean"] + grouped["std"], alpha=0.2, label='Uncertainty')

    plt.xlabel(r"$\tau$ (seconds)")
    plt.ylabel(f"{metric_name_y}")
    plt.legend()

    if save: plt.savefig(f"compare-{metric_name_x}_x_{metric_name_y}")
    plt.show()