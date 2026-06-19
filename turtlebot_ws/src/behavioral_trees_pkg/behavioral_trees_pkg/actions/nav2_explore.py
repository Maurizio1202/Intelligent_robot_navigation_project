#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
import py_trees
from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import PoseStamped
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
import tf2_geometry_msgs

from behavioral_trees_pkg.actions.action_client_interface import ActionClientInterface
from behavioral_trees_pkg.blackboard_keys import BlackboardKeys

class Nav2Explore(ActionClientInterface):
    """
    Azione per l'esplorazione autonoma.
    Esegue una validazione CONTINUA sulla Costmap Globale: se durante il viaggio 
    il nodo diventa ostruito, abortisce l'azione per passare al successivo.
    """
    def __init__(self, name="Naviga_Esplorazione", pose_key=BlackboardKeys.CURRENT_EXPLORATION_POSE.value):
        super().__init__(name, NavigateToPose, '/navigate_to_pose')
        
        self.pose_key = pose_key
        self.blackboard = py_trees.blackboard.Client(name=self.name)
        self.blackboard.register_key(key=self.pose_key, access=py_trees.common.Access.READ)
        self.blackboard.register_key(key="current_graph_node_id", access=py_trees.common.Access.READ)
        self.blackboard.register_key(key=BlackboardKeys.GLOBAL_COSTMAP.value, access=py_trees.common.Access.READ)

        self.tf_buffer = Buffer()
        self.tf_listener = None
        self.current_target_node = None

    def setup(self, **kwargs):
        super().setup(**kwargs)
        self.tf_listener = TransformListener(self.tf_buffer, self.node)
        return True

    def update(self) -> py_trees.common.Status:
        target_pose = self.blackboard.get(self.pose_key)
        node_id = self.blackboard.get("current_graph_node_id")

        if self.current_target_node != node_id:
            self.current_target_node = node_id

        # --- VALIDAZIONE CONTINUA RUNTIME ---
        # Avviene ad ogni tick! Se un ostacolo compare all'improvviso, abortisce.
        if target_pose is not None:
            if not self._is_target_safe_on_costmap(target_pose):
                self.logger.error(f"[{self.name}] 🛑 Nodo {node_id} OSTRUITO DURANTE IL VIAGGIO! Salto al prossimo.")
                
                # Restituendo SUCCESS, interrompiamo l'azione RUNNING in corso.
                # PyTrees chiamerà in automatico terminate() che fermerà il robot in sicurezza,
                # permettendo alla Sequence di estrarre la coordinata successiva.
                return py_trees.common.Status.SUCCESS

        # Se il nodo è sicuro (o lo è ancora), procediamo con la navigazione standard
        return super().update()

    def _is_target_safe_on_costmap(self, target_pose: PoseStamped) -> bool:
        """Controlla se il nodo target cade sopra un ostacolo sulla Costmap."""
        costmap_key = BlackboardKeys.GLOBAL_COSTMAP.value
        
        if not self.blackboard.exists(costmap_key):
            return True
            
        costmap = self.blackboard.get(costmap_key)
        if costmap is None:
            return True

        try:
            target_pose_copy = PoseStamped()
            target_pose_copy.header.frame_id = target_pose.header.frame_id
            target_pose_copy.pose = target_pose.pose
            
            if self.node is not None:
                target_pose_copy.header.stamp = self.node.get_clock().now().to_msg()

            target_frame = costmap.header.frame_id
            pose_in_costmap = self.tf_buffer.transform(target_pose_copy, target_frame)
            cx = pose_in_costmap.pose.position.x
            cy = pose_in_costmap.pose.position.y
        except Exception:
            # Il blocco try-except evita il crash al primo tick se il TF non è pronto
            return True 

        info = costmap.info
        origin_x = info.origin.position.x
        origin_y = info.origin.position.y
        res = info.resolution

        grid_x = int((cx - origin_x) / res)
        grid_y = int((cy - origin_y) / res)

        if grid_x < 0 or grid_x >= info.width or grid_y < 0 or grid_y >= info.height:
            return True

        idx = grid_y * info.width + grid_x
        cost = costmap.data[idx]
        
        # Ostacolo letale o spazio sconosciuto bloccano il nodo
        if cost == -1 or cost >= 90:
            return False

        return True

    def _generate_goal_msg(self):
        target_pose = self.blackboard.get(self.pose_key)
        if target_pose is None:
            return None

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = target_pose
        
        if self.node is not None:
            goal_msg.pose.header.stamp = self.node.get_clock().now().to_msg()
            
        x = goal_msg.pose.pose.position.x
        y = goal_msg.pose.pose.position.y
        self.logger.info(f"[{self.name}] Goal Esplorazione Inviato -> {self.current_target_node} (X={x:.2f}, Y={y:.2f})")
        return goal_msg