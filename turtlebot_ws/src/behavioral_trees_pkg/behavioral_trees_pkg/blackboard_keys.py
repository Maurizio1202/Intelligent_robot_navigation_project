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
 
    # — Posa iniziale —
    INITIAL_ROBOT_POSE  = "initial_robot_pose"    # PoseStamped: posa iniziale del robot in frame 'map'
    
    # — Ambiente —
    GLOBAL_COSTMAP      = "global_costmap"        # OccupancyGrid: mappa ostacoli a corto raggio
    
    # — Esplorazione (Legacy/Waypoints se ancora usati) —
    EXPLORATION_WAYPOINTS = "exploration_waypoints"

    # — Navigazione Unificata —
    # Sostituisce sia CURRENT_EXPLORATION_POSE che CURRENT_ZONE_POSE
    ACTIVE_NAV_GOAL     = "active_nav_goal"       # PoseStamped: prossimo goal per Nav2 (Globale o Zona)

    # — Stati di transizione —
    LOCAL_EXPLORATION_PENDING = "local_exploration_pending" # bool: True se dobbiamo fare la mini-esplorazione
    
    # RIMOSSI:
    # ZONE_SEARCH_INIT (sostituito dal check su active_zone_name nel nodo)
    # CURRENT_EXPLORATION_POSE (sostituito da ACTIVE_NAV_GOAL)
    # CURRENT_ZONE_POSE (sostituito da ACTIVE_NAV_GOAL)