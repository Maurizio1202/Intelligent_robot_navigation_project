#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import py_trees
import py_trees_ros.subscribers
import std_msgs.msg
import geometry_msgs.msg
import nav_msgs.msg
import rclpy

from behavioral_trees_pkg.blackboard_keys import BlackboardKeys

def build_perception_tree() -> py_trees.behaviour.Behaviour:

    """
    Costruisce l'albero comportamentale per la percezione del robot.
    """

    perception_root = py_trees.composites.Parallel(
        name="Perception Tree",
        policy=py_trees.common.ParallelPolicy.SuccessOnAll(synchronise=False),
    )

    vision_status = py_trees_ros.subscribers.ToBlackboard(
        name="Vision Node",
        topic_name="/target_detected_status",
        topic_type=std_msgs.msg.Bool,
        qos_profile=py_trees_ros.utilities.qos_profile_unlatched(),
        blackboard_variables={BlackboardKeys.TARGET_DETECTED.value: "data"},
        clearing_policy=py_trees.common.ClearingPolicy.NEVER,
    )

    vision_pose = py_trees_ros.subscribers.ToBlackboard(
        name="Pose Node",
        topic_name="/target_pose_global",
        topic_type=geometry_msgs.msg.PoseStamped,
        qos_profile=py_trees_ros.utilities.qos_profile_unlatched(),
        blackboard_variables={BlackboardKeys.TARGET_POSE.value: None},
        clearing_policy=py_trees.common.ClearingPolicy.NEVER,
    )

    initialpose = py_trees_ros.subscribers.ToBlackboard(
        name="Initial Pose Node",
        topic_name="/initialpose",
        topic_type=geometry_msgs.msg.PoseWithCovarianceStamped,
        qos_profile=py_trees_ros.utilities.qos_profile_unlatched(),
        blackboard_variables={BlackboardKeys.INITIAL_ROBOT_POSE.value: None},
        clearing_policy=py_trees.common.ClearingPolicy.NEVER,
    )

    global_costmap = py_trees_ros.subscribers.ToBlackboard(
        name="Global Costmap Node",
        topic_name="/global_costmap/costmap",
        topic_type=nav_msgs.msg.OccupancyGrid,
        qos_profile=py_trees_ros.utilities.qos_profile_unlatched(),
        blackboard_variables={BlackboardKeys.GLOBAL_COSTMAP.value: None},
        clearing_policy=py_trees.common.ClearingPolicy.NEVER,
    )

    perception_root.add_children([vision_status, vision_pose, initialpose, global_costmap])
    
    return perception_root