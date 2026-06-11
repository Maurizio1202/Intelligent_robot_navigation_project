#!/usr/bin/env python3
# -*- coding: utf-8 -*-

from enum import Enum

class BlackboardKeys(Enum):
    """
    Definisce tutte le chiavi usate nella Blackboard di py_trees.
    Usare questo Enum evita errori di battitura (typos) nel codice.
    """
    # — Visione —
    TARGET_DETECTED     = "target_detected"       # bool:        True se il target è visibile
    TARGET_POSE         = "target_pose_global"    # PoseStamped: posa globale del target in frame 'map'
 
    # — Odometry —
    ROBOT_POSE          = "robot_pose"            # Odometry:    posa corrente del robot in frame 'map'
                                                  # pubblicata da /odom e scritta da sensors_tree
    
    # Esplorazione
    EXPLORATION_WAYPOINTS = "exploration_waypoints"
    CURRENT_EXPLORATION_POSE = "current_exploration_pose"