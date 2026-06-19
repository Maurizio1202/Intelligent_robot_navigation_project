#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import py_trees
import yaml
import math
from collections import deque
from geometry_msgs.msg import PoseStamped, Point
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import ColorRGBA
from behavioral_trees_pkg.blackboard_keys import BlackboardKeys

def euler_to_quaternion(yaw, pitch=0, roll=0):
    qx = math.sin(roll/2) * math.cos(pitch/2) * math.cos(yaw/2) - math.cos(roll/2) * math.sin(pitch/2) * math.sin(yaw/2)
    qy = math.cos(roll/2) * math.sin(pitch/2) * math.cos(yaw/2) + math.sin(roll/2) * math.cos(pitch/2) * math.sin(yaw/2)
    qz = math.cos(roll/2) * math.cos(pitch/2) * math.sin(yaw/2) - math.sin(roll/2) * math.sin(pitch/2) * math.cos(yaw/2)
    qw = math.cos(roll/2) * math.cos(pitch/2) * math.cos(yaw/2) + math.sin(roll/2) * math.sin(pitch/2) * math.sin(yaw/2)
    return [qx, qy, qz, qw]

def publish_graph_state(node, marker_pub, global_graph, visited, current_id):
    if not marker_pub or not node:
        return

    marker_array = MarkerArray()
    idx = 0
    now = node.get_clock().now().to_msg()
    
    for node_id, data in global_graph.items():
        color = ColorRGBA(r=0.0, g=0.5, b=1.0, a=1.0) # Azzurro default
        if node_id == current_id:
            color = ColorRGBA(r=1.0, g=0.0, b=0.0, a=1.0) # Rosso brillante
        elif node_id in visited:
            color = ColorRGBA(r=0.0, g=1.0, b=0.0, a=0.5) # Verde semitrasparente
            
        sphere = Marker()
        sphere.header.frame_id = "map"
        sphere.header.stamp = now
        sphere.ns = "nodes_status"
        sphere.id = idx
        sphere.type = Marker.SPHERE
        sphere.action = Marker.ADD
        sphere.pose.position.x = data['x']
        sphere.pose.position.y = data['y']
        sphere.pose.position.z = 0.1
        sphere.pose.orientation.w = 1.0  
        sphere.scale.x, sphere.scale.y, sphere.scale.z = 0.25, 0.25, 0.25
        sphere.color = color
        marker_array.markers.append(sphere)
        idx += 1
        
        text = Marker()
        text.header.frame_id = "map"
        text.header.stamp = now
        text.ns = "labels_status"
        text.id = idx
        text.type = Marker.TEXT_VIEW_FACING
        text.action = Marker.ADD
        text.pose.position.x = data['x']
        text.pose.position.y = data['y']
        text.pose.position.z = 0.4
        text.pose.orientation.w = 1.0  
        text.scale.z = 0.3
        text.text = node_id
        text.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
        marker_array.markers.append(text)
        idx += 1

        for succ in data.get('successors', []):
            arrow = Marker()
            arrow.header.frame_id = "map"
            arrow.header.stamp = now
            arrow.ns = "edges_status"
            arrow.id = idx
            arrow.type = Marker.ARROW
            arrow.action = Marker.ADD
            arrow.pose.orientation.w = 1.0  
            arrow.scale.x = 0.05
            arrow.scale.y = 0.1
            arrow.scale.z = 0.1
            
            if node_id in visited and succ in visited:
                arrow.color = ColorRGBA(r=0.5, g=0.5, b=0.5, a=0.5)
            else:
                arrow.color = ColorRGBA(r=1.0, g=1.0, b=0.0, a=0.8) # Gialle

            p_start = Point()
            p_start.x, p_start.y, p_start.z = data['x'], data['y'], 0.1
            p_end = Point()
            if succ in global_graph:
                p_end.x, p_end.y, p_end.z = global_graph[succ]['x'], global_graph[succ]['y'], 0.1
                arrow.points = [p_start, p_end]
                marker_array.markers.append(arrow)
                idx += 1

    marker_pub.publish(marker_array)

class InitGraphExploration(py_trees.behaviour.Behaviour):
    def __init__(self, name="Inizializza_Grafo", file_g1="graph1.yaml", file_g2="graph2.yaml", **kwargs):
        super().__init__(name)
        self.file_g1 = file_g1
        self.file_g2 = file_g2
        self.blackboard = py_trees.blackboard.Client(name=self.name)
        self.blackboard.register_key(key=BlackboardKeys.INITIAL_ROBOT_POSE.value, access=py_trees.common.Access.READ)
        self.blackboard.register_key(key="g1_data", access=py_trees.common.Access.WRITE)
        self.blackboard.register_key(key="g2_data", access=py_trees.common.Access.WRITE)
        self.blackboard.register_key(key="global_graph", access=py_trees.common.Access.WRITE)
        self.blackboard.register_key(key="active_graph", access=py_trees.common.Access.WRITE)
        self.blackboard.register_key(key="visited_nodes", access=py_trees.common.Access.WRITE)
        self.blackboard.register_key(key="current_graph_node_id", access=py_trees.common.Access.WRITE)
        self.blackboard.register_key(key="queued_path", access=py_trees.common.Access.WRITE)
        self.blackboard.register_key(key=BlackboardKeys.CURRENT_EXPLORATION_POSE.value, access=py_trees.common.Access.WRITE)
        self._initialized = False

    def setup(self, **kwargs):
        self.node = kwargs.get('node')
        if self.node:
            self.marker_pub = self.node.create_publisher(MarkerArray, '/exploration_graph_markers', 10)
        return True

    def update(self):
        if self._initialized:
            return py_trees.common.Status.SUCCESS

        if not self.blackboard.exists(BlackboardKeys.INITIAL_ROBOT_POSE.value):
            self.logger.warning("In attesa del topic /initialpose per agganciare il grafo...")
            return py_trees.common.Status.RUNNING

        robot_pose = self.blackboard.get(BlackboardKeys.INITIAL_ROBOT_POSE.value)
        if not robot_pose:
            return py_trees.common.Status.RUNNING

        try:
            with open(self.file_g1, 'r') as f1, open(self.file_g2, 'r') as f2:
                g1 = yaml.safe_load(f1).get('graph', {})
                g2 = yaml.safe_load(f2).get('graph', {})
                
                global_graph = {**g1, **g2} 
                
                self.blackboard.set("g1_data", g1)
                self.blackboard.set("g2_data", g2)
                self.blackboard.set("global_graph", global_graph)
                
                self.blackboard.set("active_graph", 1) 
                self.blackboard.set("visited_nodes", set())
                self.blackboard.set("queued_path", [])
        except Exception as e:
            self.logger.error(f"Errore caricamento Grafi: {e}")
            return py_trees.common.Status.FAILURE

        rx = robot_pose.pose.pose.position.x
        ry = robot_pose.pose.pose.position.y
        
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
        
        self._initialized = True
        self.logger.info(f"Avvio! Entry point Grafo 1 trovato dinamicamente: {closest_node_id} (Distanza: {min_dist:.2f}m)")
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
        self.blackboard.set(BlackboardKeys.CURRENT_EXPLORATION_POSE.value, pose)

class GetNextGraphNode(py_trees.behaviour.Behaviour):
    def __init__(self, name="Calcola_Prossimo_Nodo_Grafo"):
        super().__init__(name)
        self.blackboard = py_trees.blackboard.Client(name=self.name)
        self.blackboard.register_key(key="g1_data", access=py_trees.common.Access.READ)
        self.blackboard.register_key(key="g2_data", access=py_trees.common.Access.READ)
        self.blackboard.register_key(key="global_graph", access=py_trees.common.Access.READ)
        self.blackboard.register_key(key="active_graph", access=py_trees.common.Access.WRITE)
        self.blackboard.register_key(key="visited_nodes", access=py_trees.common.Access.WRITE)
        self.blackboard.register_key(key="current_graph_node_id", access=py_trees.common.Access.WRITE)
        self.blackboard.register_key(key="queued_path", access=py_trees.common.Access.WRITE)
        self.blackboard.register_key(key=BlackboardKeys.CURRENT_EXPLORATION_POSE.value, access=py_trees.common.Access.WRITE)

    def setup(self, **kwargs):
        self.node = kwargs.get('node')
        if self.node:
            self.marker_pub = self.node.create_publisher(MarkerArray, '/exploration_graph_markers', 10)
        return True

    def update(self):
        active_graph_idx = self.blackboard.get("active_graph")
        current_graph = self.blackboard.get("g1_data") if active_graph_idx == 1 else self.blackboard.get("g2_data")
        global_graph = self.blackboard.get("global_graph")
        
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
                
                g2_data = self.blackboard.get("g2_data")
                next_id = self._get_closest_node_in_graph(current_id, g2_data, global_graph)
                
                self._update_and_set_target(current_id, next_id, global_graph)
                return py_trees.common.Status.SUCCESS
                
            else:
                self.logger.info("🟢 Grafo 2 Completato! Ricerca punto di aggancio per tornare al Grafo 1...")
                self.blackboard.set("active_graph", 1)
                self.blackboard.set("visited_nodes", set())
                self.blackboard.set("queued_path", [])
                
                g1_data = self.blackboard.get("g1_data")
                next_id = self._get_closest_node_in_graph(current_id, g1_data, global_graph)
                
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

    def _get_closest_node_in_graph(self, current_id, target_graph, global_graph):
        """Trova il nodo nel target_graph più vicino alle coordinate del nodo corrente."""
        curr_x = global_graph[current_id]['x']
        curr_y = global_graph[current_id]['y']
        
        closest_id = None
        min_dist = float('inf')

        for node_id, coords in target_graph.items():
            dist = math.hypot(coords['x'] - curr_x, coords['y'] - curr_y)
            if dist < min_dist:
                min_dist = dist
                closest_id = node_id
                
        return closest_id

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
        
        self.blackboard.set(BlackboardKeys.CURRENT_EXPLORATION_POSE.value, pose)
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