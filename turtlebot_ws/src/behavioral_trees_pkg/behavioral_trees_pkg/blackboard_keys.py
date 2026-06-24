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