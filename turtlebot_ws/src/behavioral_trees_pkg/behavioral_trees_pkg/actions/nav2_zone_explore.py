#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
import py_trees
from nav2_msgs.action import NavigateToPose
from behavioral_trees_pkg.actions.action_client_interface import ActionClientInterface
from behavioral_trees_pkg.blackboard_keys import BlackboardKeys

class Nav2ZoneExplore(ActionClientInterface):
    """
    Azione di Navigazione specifica per la Ricerca Locale.
    Punta al nodo successivo mantenendo l'orientamento calcolato dal grafo,
    permettendo al robot differenziale di avanzare fluidamente.
    """
    def __init__(self, name="Naviga_Zona"):
        super().__init__(name, NavigateToPose, '/navigate_to_pose')
        
        # Usa la nuova chiave unificata
        self.pose_key = BlackboardKeys.ACTIVE_NAV_GOAL.value
        self.blackboard = py_trees.blackboard.Client(name=self.name)
        self.blackboard.register_key(key=self.pose_key, access=py_trees.common.Access.READ)
        self.blackboard.register_key(key="current_zone_node_id", access=py_trees.common.Access.READ)

    def _generate_goal_msg(self):
        target_pose = self.blackboard.get(self.pose_key)
        target_node = self.blackboard.get("current_zone_node_id")

        if target_pose is None:
            self.logger.warning(f"[{self.name}] Nessuna posa di zona trovata sulla Blackboard!")
            return None

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = target_pose
        
        if self.node is not None:
            goal_msg.pose.header.stamp = self.node.get_clock().now().to_msg()
            
        x = goal_msg.pose.pose.position.x
        y = goal_msg.pose.pose.position.y
        self.logger.info(f"[{self.name}] Goal Zona Inviato -> {target_node} (X={x:.2f}, Y={y:.2f})")
        
        return goal_msg