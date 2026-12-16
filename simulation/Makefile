# --- Configuration ---
PYTHON         = python3
SAVED_BASE     = saved
ASSETS_BASE    = assets
GEN_CONFIG_DIR = configs/generated
LOG_FILE       = simulation.log
DATABASE       = simulations.db
CONFIG_STAMP   = $(GEN_CONFIG_DIR)/.generated_stamp
SAMPLES        = 10 

# Backup
BACKUP_DIR     = backups
TIMESTAMP      = $(shell date +%Y%m%d_%H%M%S)
ARCHIVE_NAME   = simulation_results_$(TIMESTAMP).tar.gz

# --- Scenarios and tags ---
SCENARIOS      := $(wildcard $(GEN_CONFIG_DIR)/*.json)
TAGS           := $(patsubst $(GEN_CONFIG_DIR)/%.json,%,$(SCENARIOS))
# PLANNING_ALGOS = LP SP PathLength Uniform
PLANNING_ALGOS = PathLength Uniform SP

# Placeholder files .done 
ALL_DONE_FILES = $(foreach t,$(TAGS),$(foreach a,$(PLANNING_ALGOS),$(ASSETS_BASE)/$(t)/$(a).done))

# --- Make options ---
.PRECIOUS: $(SAVED_BASE)/%.pkl
.DELETE_ON_ERROR:

# --- Timer Tool ---
TIMER = /usr/bin/time -a -o $(LOG_FILE) -f "Rule: $@ | Time: %E | MaxRAM: %MKB"

define run_and_time
    @echo "[`date +%H:%M:%S`] Starting $@" >> $(LOG_FILE)
    @$(TIMER) $(1)
    @echo "[`date +%H:%M:%S`] Finished $@" >> $(LOG_FILE)
endef

# --- Targets ---

.PHONY: all run clean clean_assets clean_saved setup_log archive
all: run

$(CONFIG_STAMP): generate_configs.py configs/default_dbps.json
	@echo "--- Generating configurations ---"
	@mkdir -p $(GEN_CONFIG_DIR)
	$(PYTHON) generate_configs.py
	@touch $@

# Solve 
$(SAVED_BASE)/%.pkl: $(CONFIG_STAMP)
	@mkdir -p $(@D)
	$(call run_and_time, $(PYTHON) solve.py \
		--config $(GEN_CONFIG_DIR)/$(firstword $(subst /, ,$*)).json \
		--algo $(notdir $*) \
		--tag $(firstword $(subst /, ,$*)) \
		--out_dir $(@D) > $(SAVED_BASE)/$*.log 2>&1)

# Run simulations and add to the database 
$(ASSETS_BASE)/%.done: $(SAVED_BASE)/%.pkl
	@mkdir -p $(@D)
	$(call run_and_time, $(PYTHON) simulate.py \
		--input $< \
		--config $(GEN_CONFIG_DIR)/$(firstword $(subst /, ,$*)).json \
		--tag $(firstword $(subst /, ,$*)) \
		--samples $(SAMPLES) > $(ASSETS_BASE)/$*.log 2>&1 )
	@touch $@

# --- Main rules --- 

run: $(ALL_DONE_FILES)

setup_log:
	@echo "===========================================" >> $(LOG_FILE)
	@echo "SIMULATION RUN - $(shell date)" >> $(LOG_FILE)
	@echo "===========================================" >> $(LOG_FILE)

# run: setup_log
# 	@echo "--- GLOBAL RUN STARTED (Simulating directly to DB) ---"
# 	@$(MAKE) execute_pipeline
# 	@echo "--- GLOBAL RUN FINISHED (See $(LOG_FILE) & $(DATABASE)) ---"

# --- Utils ---

archive:
	@mkdir -p $(BACKUP_DIR)
	@if [ -d "$(ASSETS_BASE)" ] || [ -f "$(DATABASE)" ]; then \
		tar -cvzf $(BACKUP_DIR)/$(ARCHIVE_NAME) $(ASSETS_BASE) $(DATABASE) $(LOG_FILE) $(SAVED_BASE); \
	else \
		echo "Nothing to archive"; exit 1; \
	fi

clean:
	rm -f $(LOG_FILE) $(DATABASE)
	rm -rf $(SAVED_BASE)/* $(ASSETS_BASE)/* $(GEN_CONFIG_DIR)/* $(CONFIG_STAMP)

clean_assets: 
	rm -rf $(ASSETS_BASE)/*

clean_saved: 
	rm -rf $(SAVED_BASE)/* $(ASSETS_BASE)/*