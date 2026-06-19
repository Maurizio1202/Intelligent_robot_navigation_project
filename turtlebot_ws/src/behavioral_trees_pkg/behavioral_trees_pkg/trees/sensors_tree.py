#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import py_trees
import py_trees_ros.subscribers
import std_msgs.msg
import geometry_msgs.msg
import nav_msgs.msg
from behavioral_trees_pkg.blackboard_keys import BlackboardKeys
import rclpy

def build_sensors_tree() -> py_trees.behaviour.Behaviour:
    """
    Albero parallelo che mantiene la blackboard aggiornata con i dati dei sensori.
    Subscriber attivi:
      /target_detected_status  → TARGET_DETECTED  (bool)
      /target_pose_global      → TARGET_POSE       (PoseStamped, frame 'map')
      /initialpose             → INITIAL_ROBOT_POSE (PoseWithCovarianceStamped, frame 'map')
      /global_costmap/costmap  → GLOBAL_COSTMAP     (OccupancyGrid, frame 'map')
    """
    sensors_root = py_trees.composites.Parallel(
        name="Sensori_In_Ascolto",
        policy=py_trees.common.ParallelPolicy.SuccessOnAll(synchronise=False),
    )

    # 1. Stato rilevamento target
    vision_status_sync = py_trees_ros.subscribers.ToBlackboard(
        name="Sync_Stato_Visione",
        topic_name="/target_detected_status",
        topic_type=std_msgs.msg.Bool,
        qos_profile=py_trees_ros.utilities.qos_profile_unlatched(),
        blackboard_variables={BlackboardKeys.TARGET_DETECTED.value: "data"},
        clearing_policy=py_trees.common.ClearingPolicy.NEVER,
    )

    # 2. Posa globale del target
    vision_pose_sync = py_trees_ros.subscribers.ToBlackboard(
        name="Sync_Posa_Visione",
        topic_name="/target_pose_global",
        topic_type=geometry_msgs.msg.PoseStamped,
        qos_profile=py_trees_ros.utilities.qos_profile_unlatched(),
        blackboard_variables={BlackboardKeys.TARGET_POSE.value: None},
        clearing_policy=py_trees.common.ClearingPolicy.NEVER,
    )

    # 3. Posa iniziale del robot
    initialpose_sync = py_trees_ros.subscribers.ToBlackboard(
        name="Sync_InitialPose",
        topic_name="/initialpose",
        topic_type=geometry_msgs.msg.PoseWithCovarianceStamped,
        qos_profile=py_trees_ros.utilities.qos_profile_unlatched(),
        blackboard_variables={BlackboardKeys.INITIAL_ROBOT_POSE.value: None},
        clearing_policy=py_trees.common.ClearingPolicy.NEVER,
    )

    # 4. Sincronizzazione della Global Costmap
    global_costmap_sync = py_trees_ros.subscribers.ToBlackboard(
        name="Sync_Global_Costmap",
        topic_name="/global_costmap/costmap",
        topic_type=nav_msgs.msg.OccupancyGrid,
        qos_profile=py_trees_ros.utilities.qos_profile_unlatched(),
        blackboard_variables={BlackboardKeys.GLOBAL_COSTMAP.value: None},
        clearing_policy=py_trees.common.ClearingPolicy.NEVER,
    )

    sensors_root.add_children([vision_status_sync, vision_pose_sync, initialpose_sync, global_costmap_sync])
    return sensors_root