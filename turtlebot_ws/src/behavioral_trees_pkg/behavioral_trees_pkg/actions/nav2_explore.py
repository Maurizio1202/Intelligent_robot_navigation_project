#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import math
import rclpy
import py_trees
from nav2_msgs.action import NavigateToPose
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

from behavioral_trees_pkg.actions.action_client_interface import ActionClientInterface
from behavioral_trees_pkg.blackboard_keys import BlackboardKeys

ACCEPTANCE_RADIUS = 0.3  # [m] Raggio entro il quale consideriamo il nodo raggiunto

class Nav2Explore(ActionClientInterface):
    """
    Azione per l'esplorazione: naviga verso una posa target sulla Blackboard.
    Implementa la Proximity Preemption per tagliare le curve e viaggiare fluido.
    """
    def __init__(self, name="Naviga_Esplorazione", pose_key=BlackboardKeys.CURRENT_EXPLORATION_POSE.value):
        super().__init__(name, NavigateToPose, '/navigate_to_pose')
        
        self.pose_key = pose_key
        self.blackboard = py_trees.blackboard.Client(name=self.name)
        self.blackboard.register_key(key=self.pose_key, access=py_trees.common.Access.READ)
        
        # Aggiungo la chiave del nome del nodo solo per stampare log più chiari
        self.blackboard.register_key(key="current_graph_node_id", access=py_trees.common.Access.READ)

        # Inizializzazione TF2 per leggere la posizione del robot
        self.tf_buffer = Buffer()
        self.tf_listener = None

    def setup(self, **kwargs):
        super().setup(**kwargs)
        self.tf_listener = TransformListener(self.tf_buffer, self.node)
        return True

    def update(self) -> py_trees.common.Status:
        # 1. Otteniamo lo stato normale dall'interfaccia base
        status = super().update()

        # 2. Se stiamo viaggiando (RUNNING), calcoliamo la distanza
        if status == py_trees.common.Status.RUNNING:
            target_pose = self.blackboard.get(self.pose_key)
            
            if target_pose is not None:
                tx = target_pose.pose.position.x
                ty = target_pose.pose.position.y
                
                try:
                    # Chiediamo a TF2 dov'è il robot (base_link) rispetto alla mappa
                    t = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
                    rx = t.transform.translation.x
                    ry = t.transform.translation.y
                    
                    # Teorema di Pitagora per la distanza
                    dist = math.sqrt((tx - rx)**2 + (ty - ry)**2)
                    
                    # Se siamo nel raggio di accettazione, facciamo scattare la preemption
                    if dist <= ACCEPTANCE_RADIUS:
                        target_node = self.blackboard.get("current_graph_node_id") or "Sconosciuto"
                        self.logger.info(f"[{self.name}] 🎯 Nodo {target_node} raggiunto in corsa (dist: {dist:.2f}m). Preemption per il nodo successivo!")
                        
                        # Restituiamo SUCCESS per ingannare l'albero e farlo passare al nodo successivo.
                        # Al prossimo "tick", questa classe riceverà un nuovo Goal e lo manderà a Nav2.
                        return py_trees.common.Status.SUCCESS
                        
                except Exception:
                    # Ignoriamo gli errori di TF se non è ancora pronto o si disallinea un istante
                    pass

        return status

    def _generate_goal_msg(self):
        target_pose = self.blackboard.get(self.pose_key)
        
        if target_pose is None:
            self.logger.warning(f"[{self.name}] Nessuna posa target trovata sulla Blackboard!")
            return None

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = target_pose
        
        # Aggiornamento timestamp per prevenire TF Timeout in Nav2
        if self.node is not None:
            goal_msg.pose.header.stamp = self.node.get_clock().now().to_msg()
        
        x = goal_msg.pose.pose.position.x
        y = goal_msg.pose.pose.position.y
        target_node = self.blackboard.get("current_graph_node_id") or "Sconosciuto"
        
        self.logger.info(f"[{self.name}] Generato Goal Esplorazione -> {target_node} (X={x:.2f}, Y={y:.2f})")
        
        return goal_msg