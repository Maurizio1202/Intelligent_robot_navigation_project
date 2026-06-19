#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import py_trees
import py_trees_ros.subscribers
import std_msgs.msg
import geometry_msgs.msg
import nav_msgs.msg
from behavioral_trees_pkg.blackboard_keys import BlackboardKeys
import rclpy

from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

# Crea una QoS esplicita
# standard_qos = QoSProfile(
#     reliability=ReliabilityPolicy.RELIABLE,
#     history=HistoryPolicy.KEEP_LAST,
#     depth=10
# )

def build_sensors_tree() -> py_trees.behaviour.Behaviour:
    """
    Albero parallelo che mantiene la blackboard aggiornata con i dati
    dei sensori. Gira in parallelo a tutti gli altri sotto-alberi.

    Subscriber attivi:
      /target_detected_status  → TARGET_DETECTED  (bool)
      /target_pose_global      → TARGET_POSE       (PoseStamped, frame 'map')
      /initialpose             → INITIAL_ROBOT_POSE (PoseWithCovarianceStamped, frame 'map')
    """
    sensors_root = py_trees.composites.Parallel(
        name="Sensori_In_Ascolto",
        policy=py_trees.common.ParallelPolicy.SuccessOnAll(synchronise=False),
    )

    # 1. Stato rilevamento target (True / False)
    vision_status_sync = py_trees_ros.subscribers.ToBlackboard(
        name="Sync_Stato_Visione",
        topic_name="/target_detected_status",
        topic_type=std_msgs.msg.Bool,
        qos_profile=py_trees_ros.utilities.qos_profile_unlatched(),
        blackboard_variables={BlackboardKeys.TARGET_DETECTED.value: "data"},
        clearing_policy=py_trees.common.ClearingPolicy.NEVER, # Mantiene l'ultimo valore registrato
    )

    # 2. Posa globale del target (X, Y in frame 'map')
    vision_pose_sync = py_trees_ros.subscribers.ToBlackboard(
        name="Sync_Posa_Visione",
        topic_name="/target_pose_global",
        topic_type=geometry_msgs.msg.PoseStamped,
        qos_profile=py_trees_ros.utilities.qos_profile_unlatched(),
        blackboard_variables={BlackboardKeys.TARGET_POSE.value: None},
        clearing_policy=py_trees.common.ClearingPolicy.NEVER, # Mantiene l'ultimo valore registrato
    )

    # 3. Odometry del robot → usata da Nav2Follow per il calcolo
    #    del goal con offset (punto a FOLLOW_DISTANCE dal target).
    #    TurtleBot4: il topic è /odom (frame 'odom'); se usi robot_localization
    #    con fusione IMU+odom il topic corretto è /odometry/filtered.
    initialpose_sync = py_trees_ros.subscribers.ToBlackboard(
        name="Sync_InitialPose",
        topic_name="/initialpose",
        topic_type=geometry_msgs.msg.PoseWithCovarianceStamped,
        qos_profile=rclpy.qos.QoSProfile(
            reliability=rclpy.qos.ReliabilityPolicy.BEST_EFFORT,
            history=rclpy.qos.HistoryPolicy.KEEP_LAST,
            depth=1,
        ),
        blackboard_variables={BlackboardKeys.INITIAL_ROBOT_POSE.value: None},
        clearing_policy=py_trees.common.ClearingPolicy.NEVER, # Mantiene l'ultimo valore registrato
    )

    sensors_root.add_children([vision_status_sync, vision_pose_sync, initialpose_sync])
    return sensors_root