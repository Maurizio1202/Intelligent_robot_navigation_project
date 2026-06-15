#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import py_trees
from nav2_msgs.action import NavigateToPose
from behavioral_trees_pkg.actions.action_client_interface import ActionClientInterface
from behavioral_trees_pkg.blackboard_keys import BlackboardKeys

class Nav2Explore(ActionClientInterface):
    """
    Azione per l'esplorazione: naviga verso una posa target sulla Blackboard.
    Implementa il retry automatico: salta il nodo se fallisce per 3 volte di fila.
    """
    def __init__(self, name="Naviga_Esplorazione", pose_key=BlackboardKeys.CURRENT_EXPLORATION_POSE.value):
        super().__init__(name, NavigateToPose, '/navigate_to_pose')
        
        self.pose_key = pose_key
        self.blackboard = py_trees.blackboard.Client(name=self.name)
        self.blackboard.register_key(key=self.pose_key, access=py_trees.common.Access.READ)
        self.blackboard.register_key(key="current_graph_node_id", access=py_trees.common.Access.READ)
        
        # Variabili per gestire il salto dei nodi irraggiungibili
        self.current_target_node = None
        self.failure_count = 0
        self.MAX_FAILURES = 3

    def update(self):
        # 1. Controlla se il nodo obiettivo è cambiato (se sì, azzeriamo il contatore dei fallimenti)
        node_id = self.blackboard.get("current_graph_node_id")
        if self.current_target_node != node_id:
            self.current_target_node = node_id
            self.failure_count = 0

        # 2. Esegui la normale logica dell'Action Client (viaggio verso il target)
        status = super().update()

        # 3. LOGICA DI SKIP (Se fallisce la navigazione)
        if status == py_trees.common.Status.FAILURE:
            self.failure_count += 1
            self.logger.warning(f"⚠️ Navigazione fallita verso {self.current_target_node}. Tentativo {self.failure_count}/{self.MAX_FAILURES}")
            
            if self.failure_count >= self.MAX_FAILURES:
                self.logger.error(f"❌ NODO {self.current_target_node} IRRAGGIUNGIBILE DOPO {self.MAX_FAILURES} TENTATIVI! Salto al prossimo...")
                self.failure_count = 0
                return py_trees.common.Status.SUCCESS  # <--- Finto successo per far avanzare l'albero!
            
            return py_trees.common.Status.FAILURE

        # Se ha avuto successo al primo colpo, azzera il contatore preventivamente
        if status == py_trees.common.Status.SUCCESS:
            self.failure_count = 0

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
        self.logger.info(f"[{self.name}] Generato Goal Esplorazione -> Nodo: {self.current_target_node} (X={x:.2f}, Y={y:.2f})")
        
        return goal_msg