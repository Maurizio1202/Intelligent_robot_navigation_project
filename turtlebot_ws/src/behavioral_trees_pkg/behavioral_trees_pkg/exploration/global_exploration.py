#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import py_trees
import yaml
import math
from collections import deque
from geometry_msgs.msg import PoseStamped
from visualization_msgs.msg import MarkerArray
from behavioral_trees_pkg.blackboard_keys import BlackboardKeys
import rclpy
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

from behavioral_trees_pkg.exploration.exploration_utils import publish_graph_state, get_closest_node, euler_to_quaternion

_GLOBAL_GRAPH_CACHE = {'g1': {}, 'g2': {}, 'global': {}}

class InitGraphExploration(py_trees.behaviour.Behaviour):
    def __init__(self, name="Inizializza_Grafo", file_g1="graphs/graph1.yaml", file_g2="graphs/graph2.yaml", **kwargs):
        super().__init__(name)
        self.file_g1 = file_g1
        self.file_g2 = file_g2
        self.blackboard = py_trees.blackboard.Client(name=self.name)
        
        self.blackboard.register_key(key=BlackboardKeys.INITIAL_ROBOT_POSE.value, access=py_trees.common.Access.READ)
        self.blackboard.register_key(key="active_graph", access=py_trees.common.Access.WRITE)
        self.blackboard.register_key(key="visited_nodes", access=py_trees.common.Access.WRITE)
        self.blackboard.register_key(key="current_graph_node_id", access=py_trees.common.Access.WRITE)
        self.blackboard.register_key(key="queued_path", access=py_trees.common.Access.WRITE)
        self.blackboard.register_key(key=BlackboardKeys.ACTIVE_NAV_GOAL.value, access=py_trees.common.Access.WRITE)
        
        #Registriamo il flag sulla blackboard
        self.blackboard.register_key(key="global_exploration_initialized", access=py_trees.common.Access.READ)
        self.blackboard.register_key(key="global_exploration_initialized", access=py_trees.common.Access.WRITE)

        self.tf_buffer = Buffer()
        self.tf_listener = None

    def setup(self, **kwargs):
        self.node = kwargs.get('node')
        self.tf_listener = TransformListener(self.tf_buffer, self.node)
        if self.node:
            self.marker_pub = self.node.create_publisher(MarkerArray, '/exploration_graph_markers', 10)
        return True

    def update(self):
        # 1. Controlla il flag dinamico sulla Blackboard
        if self.blackboard.exists("global_exploration_initialized") and self.blackboard.get("global_exploration_initialized"):
            return py_trees.common.Status.SUCCESS

        # 2. Continua ad aspettare la posa iniziale solo come garanzia di avvio di AMCL
        if not self.blackboard.exists(BlackboardKeys.INITIAL_ROBOT_POSE.value) or not self.blackboard.get(BlackboardKeys.INITIAL_ROBOT_POSE.value):
            self.logger.warning("In attesa del topic /initialpose per l'avvio del sistema...")
            return py_trees.common.Status.RUNNING

        # 3. Ottieni la posizione FISICA ATTUALE tramite TF (Fondamentale per i ricalcoli!)
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
            rx = t.transform.translation.x
            ry = t.transform.translation.y
        except Exception as e:
            self.logger.warning(f"[{self.name}] Attesa TF per localizzare il robot... {e}")
            return py_trees.common.Status.RUNNING

        global _GLOBAL_GRAPH_CACHE
        if not _GLOBAL_GRAPH_CACHE['global']:
            try:
                with open(self.file_g1, 'r') as f1, open(self.file_g2, 'r') as f2:
                    g1 = yaml.safe_load(f1).get('graph', {})
                    g2 = yaml.safe_load(f2).get('graph', {})
                    global_graph = {**g1, **g2} 
                    
                    _GLOBAL_GRAPH_CACHE['g1'] = g1
                    _GLOBAL_GRAPH_CACHE['g2'] = g2
                    _GLOBAL_GRAPH_CACHE['global'] = global_graph
            except Exception as e:
                self.logger.error(f"Errore caricamento Grafi: {e}")
                return py_trees.common.Status.FAILURE

        # Azzera lo stato
        self.blackboard.set("active_graph", 1) 
        self.blackboard.set("visited_nodes", set())
        self.blackboard.set("queued_path", [])

        g1 = _GLOBAL_GRAPH_CACHE['g1']
        global_graph = _GLOBAL_GRAPH_CACHE['global']
        
        # 4. Calcola il nodo più vicino alla posizione in cui si trova ORA
        closest_node_id = None
        min_dist = float('inf')

        for node_id, coords in g1.items():
            dist = math.hypot(coords['x'] - rx, coords['y'] - ry)
            if dist < min_dist:
                min_dist = dist
                closest_node_id = node_id

        self.blackboard.set("current_graph_node_id", closest_node_id)
        
        target_x = g1[closest_node_id]['x']
        target_y = g1[closest_node_id]['y']
        yaw = math.atan2(target_y - ry, target_x - rx)
        
        self._set_target_pose(target_x, target_y, yaw)
        publish_graph_state(self.node, getattr(self, 'marker_pub', None), global_graph, set(), closest_node_id)
        
        # 5. Salva il completamento sulla Blackboard
        self.blackboard.set("global_exploration_initialized", True)
        self.logger.info(f"Avvio/Riavvio Grafo Globale! Agganciato dinamicamente a: {closest_node_id} (Distanza: {min_dist:.2f}m)")
        return py_trees.common.Status.SUCCESS

    def _set_target_pose(self, x, y, yaw):
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.pose.position.x = x
        pose.pose.position.y = y
        q = euler_to_quaternion(yaw)
        pose.pose.orientation.x = q[0]
        pose.pose.orientation.y = q[1]
        pose.pose.orientation.z = q[2]
        pose.pose.orientation.w = q[3]
        self.blackboard.set(BlackboardKeys.ACTIVE_NAV_GOAL.value, pose)

class GetNextGraphNode(py_trees.behaviour.Behaviour):
    def __init__(self, name="Calcola_Prossimo_Nodo_Grafo"):
        super().__init__(name)
        self.blackboard = py_trees.blackboard.Client(name=self.name)
        
        # Niente registrazioni dizionari qui, solo stato!
        self.blackboard.register_key(key="active_graph", access=py_trees.common.Access.WRITE)
        self.blackboard.register_key(key="visited_nodes", access=py_trees.common.Access.WRITE)
        self.blackboard.register_key(key="current_graph_node_id", access=py_trees.common.Access.WRITE)
        self.blackboard.register_key(key="queued_path", access=py_trees.common.Access.WRITE)
        self.blackboard.register_key(key=BlackboardKeys.ACTIVE_NAV_GOAL.value, access=py_trees.common.Access.WRITE)

    def setup(self, **kwargs):
        self.node = kwargs.get('node')
        if self.node:
            self.marker_pub = self.node.create_publisher(MarkerArray, '/exploration_graph_markers', 10)
        return True

    def update(self):
        global _GLOBAL_GRAPH_CACHE
        active_graph_idx = self.blackboard.get("active_graph")
        
        # Legge il grafo direttamente dalla cache di sistema
        current_graph = _GLOBAL_GRAPH_CACHE['g1'] if active_graph_idx == 1 else _GLOBAL_GRAPH_CACHE['g2']
        global_graph = _GLOBAL_GRAPH_CACHE['global']
        
        visited = self.blackboard.get("visited_nodes")
        current_id = self.blackboard.get("current_graph_node_id")
        
        if self.blackboard.exists("queued_path"):
            queued_path = self.blackboard.get("queued_path")
        else:
            queued_path = []

        visited.add(current_id)
        self.blackboard.set("visited_nodes", visited)
        
        publish_graph_state(self.node, getattr(self, 'marker_pub', None), global_graph, visited, current_id)

        # TRANSIZIONE DINAMICA TRA GRAFI
        if len(visited) >= len(current_graph):
            if active_graph_idx == 1:
                self.logger.info("🟢 Grafo 1 Completato! Ricerca punto di aggancio nel Grafo 2...")
                self.blackboard.set("active_graph", 2)
                self.blackboard.set("visited_nodes", set())
                self.blackboard.set("queued_path", [])
                
                next_id = get_closest_node(current_id, _GLOBAL_GRAPH_CACHE['g2'], global_graph)
                self._update_and_set_target(current_id, next_id, global_graph)
                return py_trees.common.Status.SUCCESS
                
            else:
                self.logger.info("🟢 Grafo 2 Completato! Ricerca punto di aggancio per tornare al Grafo 1...")
                self.blackboard.set("active_graph", 1)
                self.blackboard.set("visited_nodes", set())
                self.blackboard.set("queued_path", [])
                
                next_id = get_closest_node(current_id, _GLOBAL_GRAPH_CACHE['g1'], global_graph)
                self._update_and_set_target(current_id, next_id, global_graph)
                return py_trees.common.Status.SUCCESS

        # Percorsi forzati (Coda BFS)
        if queued_path:
            next_id = queued_path.pop(0)
            self.blackboard.set("queued_path", queued_path)
            self._update_and_set_target(current_id, next_id, global_graph)
            return py_trees.common.Status.SUCCESS

        # Navigazione normale usando i Successori del grafo attivo
        successors = current_graph[current_id].get('successors', [])
        unvisited_successors = [n for n in successors if n not in visited]

        if unvisited_successors:
            next_id = unvisited_successors[0]
            self._update_and_set_target(current_id, next_id, global_graph)
            return py_trees.common.Status.SUCCESS
        
        # Vicolo Cieco (BFS Recovery)
        self.logger.info(f"Vicolo cieco in {current_id}. Ricalcolo BFS per trovare un nodo non visitato...")
        path_to_unvisited = self._bfs_find_nearest_unvisited(current_id, current_graph, visited)
        
        if path_to_unvisited:
            next_id = path_to_unvisited.pop(0)
            self.blackboard.set("queued_path", path_to_unvisited)
            self._update_and_set_target(current_id, next_id, global_graph)
            return py_trees.common.Status.SUCCESS
        
        return py_trees.common.Status.FAILURE

    def _update_and_set_target(self, current_id, next_id, global_graph):
        self.blackboard.set("current_graph_node_id", next_id)
        
        start_x = global_graph[current_id]['x']
        start_y = global_graph[current_id]['y']
        target_x = global_graph[next_id]['x']
        target_y = global_graph[next_id]['y']
        yaw = math.atan2(target_y - start_y, target_x - start_x)
        
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.pose.position.x = target_x
        pose.pose.position.y = target_y
        
        q = euler_to_quaternion(yaw)
        pose.pose.orientation.x = q[0]
        pose.pose.orientation.y = q[1]
        pose.pose.orientation.z = q[2]
        pose.pose.orientation.w = q[3]
        
        self.blackboard.set(BlackboardKeys.ACTIVE_NAV_GOAL.value, pose)
        self.logger.info(f"Prossima destinazione: {next_id}")

    def _bfs_find_nearest_unvisited(self, start_id, current_graph, visited):
        queue = deque([[start_id]])
        seen = {start_id}

        while queue:
            path = queue.popleft()
            node = path[-1]

            if node not in visited:
                return path[1:]

            for succ in current_graph[node].get('successors', []):
                if succ not in seen:
                    seen.add(succ)
                    new_path = list(path)
                    new_path.append(succ)
                    queue.append(new_path)
        return []