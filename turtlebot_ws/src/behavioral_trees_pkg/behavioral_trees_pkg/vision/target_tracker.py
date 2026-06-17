#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import numpy as np
from filterpy.kalman import KalmanFilter
from scipy.linalg import block_diag
from filterpy.common import Q_discrete_white_noise

class TargetTracker:
    """
    Filtro di Kalman (Modello a Velocità Costante 2D) per tracciare
    e predire la posizione di un target mobile (es. marker ArUco).
    """
    def __init__(self, process_variance=0.5, measurement_variance=0.05):
        # Stato X: [x, y, vx, vy]
        self.kf = KalmanFilter(dim_x=4, dim_z=2)
        
        # Matrice di Transizione di Stato (F) - Verrà aggiornata dinamicamente con il 'dt'
        self.kf.F = np.array([
            [1., 0., 1., 0.],
            [0., 1., 0., 1.],
            [0., 0., 1., 0.],
            [0., 0., 0., 1.]
        ])
        
        # Matrice di Misura (H) - Noi misuriamo solo X e Y dal sensore (ArUco)
        self.kf.H = np.array([
            [1., 0., 0., 0.],
            [0., 1., 0., 0.]
        ])
        
        # Matrice di Covarianza (P) - Incertezza iniziale
        self.kf.P *= 1000.  # Molto alta all'inizio, si abbasserà alla prima lettura
        
        # Matrice del Rumore di Misura (R) - Quanto ci fidiamo della telecamera
        self.kf.R = np.array([
            [measurement_variance, 0.],
            [0., measurement_variance]
        ])
        
        self.process_variance = process_variance
        
        # Variabili di stato interne
        self.last_timestamp = None
        self.is_initialized = False

    def reset(self):
        """Resetta il filtro (es. quando il target è perso da troppo tempo)."""
        self.kf.x = np.zeros((4, 1))
        self.kf.P = np.eye(4) * 1000.
        self.last_timestamp = None
        self.is_initialized = False

    def predict(self, current_timestamp):
        """
        Fase 1: PREDIZIONE.
        Stima dove si trova il target ora, basandosi sulla sua ultima velocità nota.
        """
        if not self.is_initialized:
            return None

        dt = current_timestamp - self.last_timestamp
        if dt <= 0:
            return self.get_position()

        # Aggiorna la matrice F con il dt reale
        self.kf.F[0, 2] = dt
        self.kf.F[1, 3] = dt

        # Aggiorna il rumore di processo (Q) in base al dt
        q = Q_discrete_white_noise(dim=2, dt=dt, var=self.process_variance)
        self.kf.Q = block_diag(q, q)

        self.kf.predict()
        self.last_timestamp = current_timestamp

        return self.get_position()

    def update(self, z_x, z_y, current_timestamp):
        """
        Fase 2: CORREZIONE.
        Fonde la predizione matematica con la misura reale della telecamera.
        """
        if not self.is_initialized:
            # Al primo avvistamento, non possiamo calcolare la velocità, settiamo solo la posa
            self.kf.x = np.array([[z_x], [z_y], [0.], [0.]])
            self.last_timestamp = current_timestamp
            self.is_initialized = True
            return self.get_position()

        # Prima prediciamo la posizione fino a 'current_timestamp'
        self.predict(current_timestamp)

        # Poi aggiorniamo (Correggiamo) con il dato reale
        z = np.array([[z_x], [z_y]])
        self.kf.update(z)

        return self.get_position()

    def get_position(self):
        """Ritorna la stima attuale (X, Y)."""
        return self.kf.x[0, 0], self.kf.x[1, 0]

    def get_velocity(self):
        """Ritorna la stima attuale della velocità (Vx, Vy)."""
        return self.kf.x[2, 0], self.kf.x[3, 0]