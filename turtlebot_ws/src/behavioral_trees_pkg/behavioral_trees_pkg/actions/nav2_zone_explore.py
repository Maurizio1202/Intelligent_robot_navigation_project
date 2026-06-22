#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
import py_trees
from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import PoseStamped
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

from behavioral_trees_pkg.actions.action_client_interface import ActionClientInterface
from behavioral_trees_pkg.blackboard_keys import BlackboardKeys

class Nav2ZoneExplore(ActionClientInterface):
    """
    Azione di Navigazione specifica per la Ricerca Locale (Zone).
    Punta alle coordinate X,Y del nodo della Zona, ma sovrascrive l'orientamento 
    del goal (Yaw) con quello ATTUALE del robot, evitando rotazioni/piroette indesiderate.
    """
    def __init__(self, name="Naviga_Zona"):
        super().__init__(name, NavigateToPose, '/navigate_to_pose')
        
        # Questa azione legge specificamente la posa generata per la zona
        self.pose_key = BlackboardKeys.CURRENT_ZONE_POSE.value
        self.blackboard = py_trees.blackboard.Client(name=self.name)
        self.blackboard.register_key(key=self.pose_key, access=py_trees.common.Access.READ)
        self.blackboard.register_key(key="current_zone_node_id", access=py_trees.common.Access.READ)
        
        self.tf_buffer = Buffer()
        self.tf_listener = None

    def setup(self, **kwargs):
        super().setup(**kwargs)
        self.tf_listener = TransformListener(self.tf_buffer, self.node)
        return True

    def _generate_goal_msg(self):
        target_pose = self.blackboard.get(self.pose_key)
        target_node = self.blackboard.get("current_zone_node_id")

        if target_pose is None:
            self.logger.warning(f"[{self.name}] Nessuna posa di zona trovata sulla Blackboard!")
            return None

        # Otteniamo l'orientamento attuale del robot
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
            current_orientation = t.transform.rotation
        except Exception:
            self.logger.warning(f"[{self.name}] TF map->base_link non pronta. Uso orientamento di default.")
            current_orientation = target_pose.pose.orientation

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = target_pose
        
        # SOVRASCRIVIAMO l'orientamento del nodo con quello del robot in questo preciso millisecondo
        goal_msg.pose.pose.orientation = current_orientation
        
        if self.node is not None:
            goal_msg.pose.header.stamp = self.node.get_clock().now().to_msg()
            
        x = goal_msg.pose.pose.position.x
        y = goal_msg.pose.pose.position.y
        self.logger.info(f"[{self.name}] Goal Zona Inviato -> {target_node} (X={x:.2f}, Y={y:.2f}) | Orientamento bloccato!")
        
        return goal_msg