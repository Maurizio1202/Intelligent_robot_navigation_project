#!/usr/bin/env python3
# -*- coding: utf-8 -*-

from enum import Enum

class BlackboardKeys(Enum):
    
    TARGET_DETECTED = "target_detected"
    TARGET_POSE = "target_pose_global"
 
    INITIAL_ROBOT_POSE = "initial_robot_pose"
    
    GLOBAL_COSTMAP = "global_costmap"
    
    EXPLORATION_WAYPOINTS = "exploration_waypoints"

    ACTIVE_NAV_GOAL = "active_nav_goal"

    LOCAL_EXPLORATION_PENDING = "local_exploration_pending"

    ACTIVE_GRAPH = "active_graph"
    VISITED_NODES = "visited_nodes"
    CURRENT_GRAPH_NODE_ID = "current_graph_node_id"
    QUEUED_PATH = "queued_path"
    GLOBAL_EXPLORATION_INITIALIZED = "global_exploration_initialized"

    ACTIVE_ZONE_NAME = "active_zone_name"
    ACTIVE_ZONE_VISITED = "active_zone_visited"
    CURRENT_ZONE_NODE_ID = "current_zone_node_id"