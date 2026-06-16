#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import py_trees
from nav2_msgs.action import NavigateToPose
from behavioral_trees_pkg.actions.action_client_interface import ActionClientInterface
from behavioral_trees_pkg.blackboard_keys import BlackboardKeys

class Nav2Explore(ActionClientInterface):
    """
    Azione per l'esplorazione: naviga verso una posa target sulla Blackboard.
    Intercetta il feedback di Nav2 e salta il nodo se il robot fa troppi recoveries.
    """
    def __init__(self, name="Naviga_Esplorazione", pose_key=BlackboardKeys.CURRENT_EXPLORATION_POSE.value):
        super().__init__(name, NavigateToPose, '/navigate_to_pose')
        
        self.pose_key = pose_key
        self.blackboard = py_trees.blackboard.Client(name=self.name)
        self.blackboard.register_key(key=self.pose_key, access=py_trees.common.Access.READ)
        self.blackboard.register_key(key="current_graph_node_id", access=py_trees.common.Access.READ)
        
        self.current_target_node = None
        self._last_recovery_count = 0
        self.MAX_RECOVERIES = 3

    def update(self):
        # 1. Tracciamo verso quale nodo stiamo andando
        node_id = self.blackboard.get("current_graph_node_id")
        if self.current_target_node != node_id:
            self.current_target_node = node_id
            self._last_recovery_count = 0

        # --- 2. CONTROLLO DEI RECOVERY IN TEMPO REALE ---
        if self._latest_feedback is not None and hasattr(self._latest_feedback, 'number_of_recoveries'):
            recoveries = self._latest_feedback.number_of_recoveries
            
            # Stampiamo un log solo quando il numero cambia, per non intasare il terminale
            if recoveries > self._last_recovery_count:
                self.logger.warning(f"⚠️ Ostacolo rilevato! Nav2 sta eseguendo un recovery ({recoveries}/{self.MAX_RECOVERIES})")
                self._last_recovery_count = recoveries

            # Se supera la soglia, annulliamo il goal e consideriamo la navigazione completa
            if recoveries >= self.MAX_RECOVERIES:
                self.logger.error(f"❌ NODO {self.current_target_node} OSTRUITO! (Raggiunti {self.MAX_RECOVERIES} recoveries). Abbandono!")
                
                self.cancel_goal()
                self._reset_state()
                self._last_recovery_count = 0
                
                # Finto SUCCESS per far credere al BT di aver finito, così calcola subito il percorso per il nodo dopo
                return py_trees.common.Status.SUCCESS

        # --- 3. Esecuzione standard ---
        status = super().update()

        # --- 4. Sicurezza: Se Nav2 abortisce prima ancora di fare i recovery ---
        if status == py_trees.common.Status.FAILURE:
            self.logger.error(f"❌ NAVIGAZIONE ABORTITA verso {self.current_target_node}! Salto al prossimo...")
            self._last_recovery_count = 0
            return py_trees.common.Status.SUCCESS

        return status

    def _generate_goal_msg(self):
        target_pose = self.blackboard.get(self.pose_key)
        
        if target_pose is None:
            self.logger.warning(f"[{self.name}] Nessuna posa target trovata sulla Blackboard!")
            return None

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = target_pose
        
        if self.node is not None:
            goal_msg.pose.header.stamp = self.node.get_clock().now().to_msg()
        
        x = goal_msg.pose.pose.position.x
        y = goal_msg.pose.pose.position.y
        self.logger.info(f"[{self.name}] Generato Goal Esplorazione -> Nodo: {self.current_target_node} (X={x:.2f}, Y={y:.2f})")
        
        return goal_msg