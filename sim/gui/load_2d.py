from typing import List 

import numpy as np
from vispy.scene import SceneCanvas, visuals
from vispy.geometry import PolygonData
from vispy.scene.visuals import Mesh
from vispy.scene.cameras import PanZoomCamera
from vispy.scene.visuals import XYZAxis

from PyQt5.QtWidgets import QApplication, QMainWindow, QVBoxLayout, QHBoxLayout, QWidget, QSlider, QPushButton
from PyQt5.QtCore import Qt

from env import *

def is_valid_polygon(poly, tol=1e-9):
    poly = np.asarray(poly)
    unique = np.unique(poly, axis=0)
    if len(unique) < 3:
        return False
    
    # Check area (shoelace formula)
    x, y = unique[:, 0], unique[:, 1]
    area = 0.5 * np.abs(np.dot(x, np.roll(y, 1)) - np.dot(y, np.roll(x, 1)))
    return area > tol

class Env2DWindow(QMainWindow):

    def __init__(self, vertices_2d:List, trajectories:List, actives:List, buffer_size:int): 

        super().__init__()
        self.setWindowTitle("2d map")
        self.resize(900,700)

        widget = QWidget()
        self.setCentralWidget(widget) 
        layout= QVBoxLayout(widget) 

        # --- Vispy canvas --- 
        self.canvas = SceneCanvas(bgcolor='white', 
                                  keys='interactive', 
                                  show=True,
                                  config={'samples': 8})
        layout.addWidget(self.canvas.native) 

        # --- Camera --- 
        self.view = self.canvas.central_widget.add_view()
        self.view.camera = PanZoomCamera(aspect=1)
        self.view.camera.set_range(x=(-buffer_size, buffer_size), y=(-buffer_size, buffer_size))

        # --- Trajectories --- 
        self.trajectories = np.asarray(trajectories) # (T,N,2)
        self.actives = np.asarray(actives) # (T,N)
        if self.trajectories.shape[2] != 2: 
            raise ValueError("The Env2DWindow object is expecting 2d trajectories.")  
        
        # --- Positions ---
        self.scatter = visuals.Markers()
        self.scatter.set_data(self.trajectories[0], face_color='red', size=5)
        self.view.add(self.scatter)

        # --- Polygons ---
        self.add_polygons(vertices_2d)

        # --- Timer --- 
        from PyQt5.QtCore import QTimer
        self.timer = QTimer()
        self.timer.timeout.connect(self.update_frame) # <-- change the displayed frame
        self.timer.start(16)  # ~60 FPS -- whatever the time spent between two frames. 

        # --- Time slider ---
        self.step = 0
        self.n_steps = self.trajectories.shape[0] 
        self.slider = QSlider(Qt.Orientation.Horizontal)
        self.slider.setRange(0, self.trajectories.shape[0])  # example 0–100
        self.slider.setValue(0)
        #self.slider.valueChanged.connect(self.on_slider_change) <-- update step as int(x%) of number of frames
        layout.addWidget(self.slider)

        # --- Play/Pause button ---
        btn_layout = QHBoxLayout()
        layout.addLayout(btn_layout)
        btn_layout.addStretch()  # left spacer
        self.play_button = QPushButton("Pause")
        self.play_button.setFixedWidth(50)
        self.play_button.setCheckable(True)
        self.play_button.clicked.connect(self.on_play_pause)
        btn_layout.addWidget(self.play_button)
        btn_layout.addStretch()  # right spacer


    def add_polygons(self, vertices_2d:List):
        """
        Build the polygons (static obstacle) of the environment.
        """

        for poly in vertices_2d:
            if not is_valid_polygon(poly):
                continue

            pdata = PolygonData(np.asarray(poly))
            verts, faces = pdata.triangulate()

            mesh = visuals.Mesh(vertices=verts, 
                                faces=faces,
                                color=(0.5, 0.7, 1, 0.7), 
                                shading=None)
            
            # l = visuals.Line(
            #         pos=np.asarray(poly),
            #        color='black',
            #        width=2.0,
            #        method='agg',
            #        antialias=True)
            
            self.view.add(mesh)
            #self.view.add(l)

    def on_play_pause(self, checked):
        """Start/stop the timer"""
        if checked:
            self.play_button.setText("Pause")
            self.timer.start()
        else:
            self.play_button.setText("Play")
            self.timer.stop()

    def update_frame(self): 
        """Call the next frame""" 
        
        value = self.slider.value() + 1
        if value > self.slider.maximum():
            value = self.slider.minimum()
        self.slider.setValue(value)

        mask = self.actives[value] == 1
        position = self.trajectories[value]

        self.scatter.set_data(position[mask])

