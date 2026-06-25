#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
import py_trees

from nav2_msgs.action import NavigateToPose
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
from nav2_msgs.srv import ClearEntireCostmap
from behavioral_trees_pkg.actions.action_client_interface import ActionClientInterface
from behavioral_trees_pkg.blackboard_keys import BlackboardKeys

class Nav2ZoneExplore(ActionClientInterface):

    """
    Comportamento per l'esplorazione locale di una zona utilizzando Nav2.
    """

    def __init__(self, name="Local Nav2 Zone Exploration"):

        """
        Inizializza il comportamento per l'esplorazione locale di una zona utilizzando Nav2.
        """

        super().__init__(name, NavigateToPose, '/navigate_to_pose')
        
        self.pose_key = BlackboardKeys.ACTIVE_NAV_GOAL.value
        self.blackboard = py_trees.blackboard.Client(name=self.name)
        self.blackboard.register_key(key=self.pose_key, access=py_trees.common.Access.READ)
        self.blackboard.register_key(key=BlackboardKeys.CURRENT_ZONE_NODE_ID.value, access=py_trees.common.Access.READ)
        self.blackboard.register_key(key=BlackboardKeys.GLOBAL_COSTMAP.value, access=py_trees.common.Access.READ)

        self.tf_buffer = Buffer()
        self.tf_listener = None
        self.current_target_node = None
    
    def setup(self, **kwargs):

        """
        Configura il comportamento per l'esplorazione locale di una zona utilizzando Nav2.
        """

        super().setup(**kwargs)
        self.tf_listener = TransformListener(self.tf_buffer, self.node)
        self.cec_client = self.node.create_client(ClearEntireCostmap, '/global_costmap/clear_entirely_global_costmap')
        return True
    
    def update(self) -> py_trees.common.Status:

        """
        Aggiorna lo stato del comportamento per l'esplorazione locale di una zona utilizzando Nav2.
        """

        target_pose = self.blackboard.get(self.pose_key)
        node_id = self.blackboard.get(BlackboardKeys.CURRENT_ZONE_NODE_ID.value)

        if self.current_target_node != node_id:
            req = ClearEntireCostmap.Request()
            if self.cec_client.wait_for_service(timeout_sec=1.0):
                self.logger.info(f"[{self.name}] Richiesta di pulizia della Costmap Globale inviata per il nodo {node_id}.")
                self.future = self.cec_client.call_async(req)
            else:
                self.logger.error(f"[{self.name}] 🛑 Servizio di pulizia della Costmap Globale non disponibile per il nodo {node_id}.")
            self.current_target_node = node_id

        if target_pose is not None:
            if not self._is_target_safe_on_costmap(target_pose):
                self.logger.error(f"[{self.name}] 🛑 Nodo {node_id} OSTRUITO DURANTE IL VIAGGIO! Salto al prossimo.")
                
                return py_trees.common.Status.SUCCESS

        return super().update()
    
    def _generate_goal_msg(self):

        """
        Genera il messaggio del goal da inviare all'ActionServer ROS2.
        """
        
        target_pose = self.blackboard.get(self.pose_key)
        target_node = self.blackboard.get(BlackboardKeys.CURRENT_ZONE_NODE_ID.value)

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