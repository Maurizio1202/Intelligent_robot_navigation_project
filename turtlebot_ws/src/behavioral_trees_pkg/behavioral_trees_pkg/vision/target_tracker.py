#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import numpy as np
from filterpy.kalman import KalmanFilter
from scipy.linalg import block_diag
from filterpy.common import Q_discrete_white_noise

class TargetTracker:
    def __init__(self, process_variance=0.5, measurement_variance=0.05):
        self.kf = KalmanFilter(dim_x=4, dim_z=2)
        
        self.kf.F = np.array([
            [1., 0., 1., 0.],
            [0., 1., 0., 1.],
            [0., 0., 1., 0.],
            [0., 0., 0., 1.]
        ])
        
        self.kf.H = np.array([
            [1., 0., 0., 0.],
            [0., 1., 0., 0.]
        ])
        
        self.kf.P *= 1000.
        self.kf.R = np.array([
            [measurement_variance, 0.],
            [0., measurement_variance]
        ])
        
        self.process_variance = process_variance

        self.last_timestamp = None
        self.is_initialized = False

    def reset(self):
        self.kf.x = np.zeros((4, 1))
        self.kf.P = np.eye(4) * 1000.
        self.last_timestamp = None
        self.is_initialized = False

    def predict(self, current_timestamp):
        if not self.is_initialized:
            return None

        dt = current_timestamp - self.last_timestamp
        if dt <= 0:
            return self.get_position()

        self.kf.F[0, 2] = dt
        self.kf.F[1, 3] = dt

        q = Q_discrete_white_noise(dim=2, dt=dt, var=self.process_variance)
        self.kf.Q = block_diag(q, q)

        self.kf.predict()
        self.last_timestamp = current_timestamp

        return self.get_position()

    def update(self, z_x, z_y, current_timestamp):
        if not self.is_initialized:
            self.kf.x = np.array([[z_x], [z_y], [0.], [0.]])
            self.last_timestamp = current_timestamp
            self.is_initialized = True
            return self.get_position()

        self.predict(current_timestamp)

        z = np.array([[z_x], [z_y]])
        self.kf.update(z)

        return self.get_position()

    def get_position(self):
        """Ritorna la stima attuale (X, Y)."""
        return self.kf.x[0, 0], self.kf.x[1, 0]

    def get_velocity(self):
        """Ritorna la stima attuale della velocità (Vx, Vy)."""
        return self.kf.x[2, 0], self.kf.x[3, 0]