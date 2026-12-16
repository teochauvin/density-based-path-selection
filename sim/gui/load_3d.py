from typing import List 

import numpy as np
from vispy.scene import SceneCanvas
from vispy.scene.visuals import Mesh
from vispy.scene.cameras import TurntableCamera
from vispy.scene.visuals import XYZAxis
from PyQt5.QtWidgets import QApplication, QMainWindow, QVBoxLayout, QWidget

from env import *

# utils -- in a separate file 
def extrude_polygon(vertices_2d, height):
    """
    vertices_2d: Nx2 array of polygon vertices (ordered CW or CCW)
    height: extrusion height along z-axis
    Returns: vertices_3d (M x 3), faces (K x 3) suitable for 
    """
    vertices_2d = np.array(vertices_2d, dtype=np.float32)
    N = vertices_2d.shape[0]

    # Bottom and top vertices
    bottom = np.hstack([vertices_2d, np.zeros((N,1),dtype=np.float32)])
    top    = np.hstack([vertices_2d, np.full((N,1), height, dtype=np.float32)])
    vertices_3d = np.vstack([bottom, top])

    faces = []

    # Bottom face (triangulate fan)
    for i in range(1, N-1):
        faces.append([0, i, i+1])

    # Top face (triangulate fan, reversed winding)
    for i in range(1, N-1):
        faces.append([N, N+i+1, N+i])

    # Side faces (two triangles per side)
    for i in range(N):
        i_next = (i+1) % N
        # bottom_i, bottom_next, top_i
        faces.append([i, i_next, N + i])
        # top_i, bottom_next, top_next
        faces.append([N + i, i_next, N + i_next])

    faces = np.array(faces, dtype=np.uint32)
    return vertices_3d, faces

def camera_forward_vector(camera):
    # Convert degrees to radians
    az = np.radians(camera.azimuth)
    el = np.radians(camera.elevation)

    # TurntableCamera looks from a spherical coordinate
    x = -np.cos(el) * np.sin(az)
    y = np.cos(el) * np.cos(az)
    z = np.sin(el)
    vec = np.array([x, y, z], dtype=np.float32)
    # Normalize
    vec /= np.linalg.norm(vec)
    return vec

# NOTE: FUN2HAVE.
# TODO: Env2DWindow 

# TODO: Pyqt option - time slider and moving objects + smooth 

# TODO: show/hide trajectories, hitboxes, layers

# TODO: generate data --> build metrics and save figures one by one and aggregated 

# TODO: handle empty cases (should already be fine) 

# 
# Example usage with VisPy
class Env3DWindow(QMainWindow):

    def __init__(self, vertices_2d, heights, buffer_size):

        super().__init__()
        self.setWindowTitle("extruded 2d map")
        self.resize(900,700)

        widget = QWidget()
        self.setCentralWidget(widget)
        layout = QVBoxLayout(widget)

        # vispy canvas 
        self.canvas = SceneCanvas(bgcolor='white', keys='interactive', show=True)
        layout.addWidget(self.canvas.native)

        # initialize camera 
        self.view = self.canvas.central_widget.add_view()
        self.view.camera = TurntableCamera(fov=45, azimuth=30, elevation=30, distance=10)

        # xyz axes
        axis = XYZAxis(parent=self.view.scene)
        axis.transform.scale = (100, 100, 100)  # size of axes
        axis.transform.translate = (0, 0, 0)  # position

        # build extruded polygon 
        self.build_mesh(vertices_2d, heights, buffer_size)

        # Movement parameters
        self.move_speed = 2.0
        self.keys_pressed = set()

        # Timer for smooth movement
        from PyQt5.QtCore import QTimer
        self.timer = QTimer()
        self.timer.timeout.connect(self.update_camera)
        self.timer.start(16)  # ~60 FPS

        # Keyboard events
        self.canvas.events.key_press.connect(self.on_key_press)
        self.canvas.events.key_release.connect(self.on_key_release)

    def fit_camera(self, verts, margin=0.5):
        """
        Automatically fits the camera to see the entire scene
        """

        min_xyz = verts.min(axis=0)
        max_xyz = verts.max(axis=0)
        center = (min_xyz + max_xyz) / 2
        radius = np.linalg.norm(max_xyz - min_xyz)/2 * (1+margin)

        self.view.camera.center = tuple(center)
        self.view.camera.distance = radius

    def build_mesh(self, vertices_2d:List, heights:List, buffer_size:float): 
        """
        Build the batched mesh that describe the 3d static scene. 
        """

        all_verts = []
        all_faces = []
        vert_offset = 0

        for poly, height in zip(vertices_2d, heights):
            verts, faces = extrude_polygon(poly, height=height)
            all_verts.append(verts)
            all_faces.append(faces + vert_offset)
            vert_offset += verts.shape[0]

        all_verts = np.vstack(all_verts)
        all_faces = np.vstack(all_faces)

        # XY plane at z=0
        square_verts = np.array([
            [-buffer_size, -buffer_size, 0],
            [buffer_size, -buffer_size, 0],
            [buffer_size, buffer_size, 0],
            [-buffer_size, buffer_size, 0]
        ], dtype=np.float32)

        # triangles for the square
        square_faces = np.array([
            [0, 1, 2],
            [0, 2, 3]
        ], dtype=np.uint32)

        # The different meshes
        Mesh(vertices=all_verts, faces=all_faces, parent=self.view.scene, color=(0.6,0.6,0.6,1.0), shading='smooth')
        Mesh(vertices=square_verts, faces=square_faces, color=(0.8,0.8,0.8,1.0), parent=self.view.scene)

        # set the came to see the entire scene
        self.fit_camera(all_verts)

    def on_key_press(self, event):
        self.keys_pressed.add(event.key.name.lower())

    def on_key_release(self, event):
        key = event.key.name.lower()
        if key in self.keys_pressed:
            self.keys_pressed.remove(key)

    def update_camera(self):
        center = np.array(self.view.camera.center)
        toward_vector = camera_forward_vector(self.view.camera)[:2] # projection on xy plane
        right_vector = np.array([toward_vector[1], -toward_vector[0]])

        # Map ZQSD to forward/backward/left/right only on XY plane
        if 'z' in self.keys_pressed:  # forward 
            center[:2] += toward_vector*self.move_speed
        if 's' in self.keys_pressed:  # backward
            center[:2] -= toward_vector*self.move_speed
        if 'q' in self.keys_pressed:  # left
            center[:2] -= right_vector*self.move_speed
        if 'd' in self.keys_pressed:  # right
            center[:2] += right_vector*self.move_speed

        self.view.camera.center = tuple(center)



if __name__ == "__main__":
    app = QApplication([])

    vertices_2d, heights = import_geometries("lyon") 
    win = Env3DWindow(vertices_2d, heights, 500)
    win.show()
    app.exec_()

