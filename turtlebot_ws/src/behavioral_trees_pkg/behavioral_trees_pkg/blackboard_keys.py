#!/usr/bin/env python3
# -*- coding: utf-8 -*-

from enum import Enum

class BlackboardKeys(Enum):
    
    """
    Enum per le chiavi della blackboard utilizzate nell'albero comportamentale.
    """
    
    # Chiavi per la gestione del target
    TARGET_DETECTED = "target_detected"
    TARGET_POSE = "target_pose_global"
    
    # Chiave per la gestione della pose iniziale del robot
    INITIAL_ROBOT_POSE = "initial_robot_pose"

    # Chiave per la gestione del goal di navigazione attivo
    ACTIVE_NAV_GOAL = "active_nav_goal"

    # Chiave per la gestione della global costmap
    GLOBAL_COSTMAP = "global_costmap"
    
    # Chiavi per la gestione della mappa globale e dei waypoint di esplorazione
    EXPLORATION_WAYPOINTS = "exploration_waypoints"
    ACTIVE_GRAPH = "active_graph"
    VISITED_NODES = "visited_nodes"
    CURRENT_GRAPH_NODE_ID = "current_graph_node_id"
    QUEUED_PATH = "queued_path"
    GLOBAL_EXPLORATION_INITIALIZED = "global_exploration_initialized"

    # Chiavi per la gestione dell'esplorazione locale
    ACTIVE_ZONE_NAME = "active_zone_name"
    ACTIVE_ZONE_VISITED = "active_zone_visited"
    CURRENT_ZONE_NODE_ID = "current_zone_node_id"
    LOCAL_EXPLORATION_PENDING = "local_exploration_pending"