#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import py_trees
from nav2_msgs.action import NavigateToPose
from behavioral_trees_pkg.actions.action_client_interface import ActionClientInterface
from behavioral_trees_pkg.blackboard_keys import BlackboardKeys

class Nav2Explore(ActionClientInterface):
    """
    Azione per l'esplorazione: naviga semplicemente verso una posa target sulla Blackboard.
    """
    def __init__(self, name="Naviga_Esplorazione", pose_key=BlackboardKeys.TARGET_POSE.value):
        super().__init__(name, NavigateToPose, '/navigate_to_pose')
        
        self.pose_key = pose_key
        self.blackboard = py_trees.blackboard.Client(name=self.name)
        self.blackboard.register_key(key=self.pose_key, access=py_trees.common.Access.READ)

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
        self.logger.info(f"[{self.name}] Generato Goal Esplorazione -> X={x:.2f}, Y={y:.2f}")
        
        return goal_msg
    
    def _interpret_result(self, status: int) -> py_trees.common.Status:
        from action_msgs.msg import GoalStatus # Assicurati di avere questo import se non c'è già
        
        if status == GoalStatus.STATUS_SUCCEEDED:
            return py_trees.common.Status.SUCCESS
            
        # Se siamo qui, Nav2 ha abortito. Lo stampiamo a schermo prima che il BT mascheri l'errore.
        self.logger.error(f"🛑 [{self.name}] OSTACOLO RILEVATO! Navigazione abortita. Verrà calcolato il prossimo nodo.")
        return py_trees.common.Status.FAILURE