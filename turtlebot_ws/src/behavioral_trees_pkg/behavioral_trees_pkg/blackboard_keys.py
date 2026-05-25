#!/usr/bin/env python3
# -*- coding: utf-8 -*-

from enum import Enum

class BlackboardKeys(Enum):
    """
    Definisce tutte le chiavi usate nella Blackboard di py_trees.
    Usare questo Enum evita errori di battitura (typos) nel codice.
    """
    # Visione e Stato
    TARGET_DETECTED = "target_detected"
    
    # Navigazione e Pose (le useremo in seguito con i veri Action Server)
    TARGET_POSE = "target_pose"
    ROBOT_POSE = "robot_pose"
    
    # Esplorazione
    EXPLORATION_WAYPOINTS = "exploration_waypoints"