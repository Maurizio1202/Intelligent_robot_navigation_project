#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
import py_trees
from nav2_msgs.action import NavigateToPose
from behavioral_trees_pkg.actions.action_client_interface import ActionClientInterface
from behavioral_trees_pkg.blackboard_keys import BlackboardKeys

class Nav2NavigateToPose(ActionClientInterface):
    """
    Nodo Action Client con DEBUG AVANZATO per leggere le risposte di Nav2.
    """
    def __init__(self, name="Naviga_Verso_Target"):
        super().__init__(name, NavigateToPose, '/navigate_to_pose')
        
        self.blackboard = py_trees.blackboard.Client(name=self.name)
        self.blackboard.register_key(key=BlackboardKeys.TARGET_POSE.value, access=py_trees.common.Access.READ)

    def _send_goal(self):
        target_pose = self.blackboard.get(BlackboardKeys.TARGET_POSE.value)
        
        if target_pose is None:
            self.logger.warning("Nessuna posa target trovata sulla Blackboard!")
            return

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = target_pose
        
        # AGGIORNAMENTO DEL TIMESTAMP: Fondamentale per Nav2! 
        # Se il tempo è vecchio, Nav2 scarta il goal per "TF Timeout"
        if hasattr(self, 'node') and self.node is not None:
            goal_msg.pose.header.stamp = self.node.get_clock().now().to_msg()
        
        frame = goal_msg.pose.header.frame_id
        x = goal_msg.pose.pose.position.x
        y = goal_msg.pose.pose.position.y
        
        self.logger.info(f"▶️ INVIANDO GOAL A NAV2 -> Frame: '{frame}', X={x:.2f}, Y={y:.2f}")
        
        # Invio asincrono e aggancio della callback di risposta
        self._goal_future = self._action_client.send_goal_async(goal_msg)
        self._goal_future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        """Questa funzione viene chiamata appena Nav2 decide se accettare o scartare il goal."""
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.logger.error("❌ NAV2 HA RIFIUTATO IL GOAL! (Controlla il terminale di Nav2 per il motivo)")
            return

        self.logger.info("✅ NAV2 HA ACCETTATO IL GOAL! Inizio a muovere le ruote...")
        
        # Ora chiediamo a Nav2 di avvisarci quando ha finito (o se fallisce a metà strada)
        self._get_result_future = goal_handle.get_result_async()
        self._get_result_future.add_done_callback(self.get_result_callback)

    def get_result_callback(self, future):
        """Questa funzione viene chiamata quando il movimento finisce o fallisce."""
        status = future.result().status
        self.logger.info(f"🏁 NAVIGAZIONE CONCLUSA con codice di stato: {status}")