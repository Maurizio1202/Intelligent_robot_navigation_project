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
    Prima di muoversi, pre-valida il nodo target sulla Local Costmap.
    Se il nodo è ostruito, lo salta immediatamente.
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
        # Flag per validare il nodo una sola volta alla partenza
        self._node_validated = False  

    def setup(self, **kwargs):
        super().setup(**kwargs)
        self.tf_listener = TransformListener(self.tf_buffer, self.node)
        return True

    def update(self) -> py_trees.common.Status:
        target_pose = self.blackboard.get(self.pose_key)
        node_id = self.blackboard.get("current_graph_node_id")

        # Se passiamo a un nuovo nodo, resettiamo la validazione
        if self.current_target_node != node_id:
            self.current_target_node = node_id
            self._node_validated = False

        # --- PRE-VALIDAZIONE SULLA COSTMAP ---
        if not self._node_validated and target_pose is not None:
            if not self._is_target_safe_on_costmap(target_pose):
                self.logger.error(f"[{self.name}] 🛑 Nodo {node_id} BLOCCATO fisicamente dalla Costmap! Salto al prossimo.")
                self._node_validated = False # Pronti per il prossimo
                
                # Ritornando SUCCESS facciamo credere all'albero di aver finito, 
                # così estrae subito le coordinate del nodo successivo dal grafo!
                return py_trees.common.Status.SUCCESS
            
            # Se è sicuro, lo validiamo per non ricalcolare la costmap ad ogni tick mentre viaggiamo
            self._node_validated = True

        # Se il nodo è sicuro, procediamo con la navigazione standard
        return super().update()

    def _is_target_safe_on_costmap(self, target_pose: PoseStamped) -> bool:
        """Controlla se il nodo target cade sopra un ostacolo sulla Costmap Globale."""
        costmap_key = BlackboardKeys.GLOBAL_COSTMAP.value
        
        # 1. Controlla che la chiave sia stata effettivamente popolata sulla Blackboard
        if not self.blackboard.exists(costmap_key):
            self.logger.warning(f"[{self.name}] ⏳ EXIT 1: Chiave '{costmap_key}' non registrata sulla blackboard!")
            return True
            
        # 2. Ora è sicuro usare get()
        costmap = self.blackboard.get(costmap_key)
        if costmap is None:
            self.logger.warning(f"[{self.name}] ⏳ EXIT 2: La costmap è None (il Subscriber non ha ancora ricevuto messaggi).")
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
        except Exception as e:
            self.logger.warning(f"[{self.name}] ⚠️ EXIT 3: Attesa TF (Fallita transform da {target_pose.header.frame_id} a {costmap.header.frame_id}): {e}")
            return True 

        info = costmap.info
        origin_x = info.origin.position.x
        origin_y = info.origin.position.y
        res = info.resolution

        grid_x = int((cx - origin_x) / res)
        grid_y = int((cy - origin_y) / res)

        # DEBUG: Stampiamo le coordinate calcolate prima di fare il check dei confini
        self.logger.info(f"[{self.name}] DEBUG GRID: Nodo in (X={cx:.2f}, Y={cy:.2f}) -> Cella mappa: [{grid_x}, {grid_y}]. Dimensioni Mappa: {info.width}x{info.height}")

        if grid_x < 0 or grid_x >= info.width or grid_y < 0 or grid_y >= info.height:
            self.logger.warning(f"[{self.name}] ❌ EXIT 4: Nodo fuori dai confini della costmap globale!")
            return True

        idx = grid_y * info.width + grid_x
        cost = costmap.data[idx]
        self.logger.info(f"[{self.name}] ✅ Validazione Nodo {self.current_target_node} sulla Costmap -> Costo: {cost}")
        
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
        self.logger.info(f"[{self.name}] Goal Esplorazione -> {self.current_target_node} (X={x:.2f}, Y={y:.2f})")
        return goal_msg