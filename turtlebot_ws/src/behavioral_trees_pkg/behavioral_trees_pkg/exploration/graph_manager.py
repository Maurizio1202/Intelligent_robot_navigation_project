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
import rclpy
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

# --- CACHE INTERNE DEL MODULO (Niente più dizionari sulla Blackboard!) ---
_GLOBAL_GRAPH_CACHE = {'g1': {}, 'g2': {}, 'global': {}}
_ZONE_CACHE = {}  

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

def get_closest_node(reference, target_graph, global_graph=None):
    """
    Trova il nodo più vicino in target_graph partendo da un punto di riferimento.
    
    :param reference: L'ID del nodo corrente (str) OPPURE una tupla di coordinate (x, y).
    :param target_graph: Il dizionario del grafo in cui cercare.
    :param global_graph: Il grafo globale (richiesto solo se reference è un ID str).
    """
    # Caso 1: È passato un ID nodo
    if isinstance(reference, str) and global_graph is not None:
        curr_x = global_graph[reference]['x']
        curr_y = global_graph[reference]['y']
        
    # Caso 2: Sono passate direttamente le coordinate
    elif isinstance(reference, (tuple, list)) and len(reference) == 2:
        curr_x, curr_y = reference[0], reference[1]
        
    else:
        raise ValueError("Parametro 'reference' non valido: usa una tupla (x,y) o un ID nodo valido (con global_graph).")
        
    closest_id = None
    min_dist = float('inf')

    for node_id, coords in target_graph.items():
        dist = math.hypot(coords['x'] - curr_x, coords['y'] - curr_y)
        if dist < min_dist:
            min_dist = dist
            closest_id = node_id
    
    return closest_id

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
        
        # NUOVO: Registriamo il flag sulla blackboard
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

def get_yaw_from_quaternion(q):
    """Semplice conversione quaternione -> yaw per la Similarità Coseno"""
    siny_cosp = 2 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)

class InitLocalSearch(py_trees.behaviour.Behaviour):
    def __init__(self, name="Inizializza_Ricerca_Zona"):
        super().__init__(name)
        self.blackboard = py_trees.blackboard.Client(name=self.name)
        self.blackboard.register_key(key="active_zone_name", access=py_trees.common.Access.READ)
        self.blackboard.register_key(key="active_zone_name", access=py_trees.common.Access.WRITE)
        self.blackboard.register_key(key="active_zone_visited", access=py_trees.common.Access.WRITE)
        self.blackboard.register_key(key="current_zone_node_id", access=py_trees.common.Access.WRITE)
        self.blackboard.register_key(key=BlackboardKeys.ACTIVE_NAV_GOAL.value, access=py_trees.common.Access.WRITE)
        self.blackboard.register_key(key=BlackboardKeys.LOCAL_EXPLORATION_PENDING.value, access=py_trees.common.Access.WRITE)
        self.blackboard.register_key(key=BlackboardKeys.TARGET_POSE.value,access=py_trees.common.Access.READ)

        self.tf_buffer = Buffer()
        self.tf_listener = None

    def setup(self, **kwargs):
        self.node = kwargs.get('node')
        self.tf_listener = TransformListener(self.tf_buffer, self.node)
        if self.node:
            self.marker_pub = self.node.create_publisher(MarkerArray, '/local_exploration_graph', 10)
        return True

    def update(self):
        current_zone = self.blackboard.get("active_zone_name")
        if current_zone:  
            return py_trees.common.Status.SUCCESS

        self.logger.info(f"🔍 [{self.name}] Target perso. Avvio analisi Zone di fallback...")

        try:
            t = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
            rx = t.transform.translation.x
            ry = t.transform.translation.y
        except Exception as e:
            self.logger.warning(f"[{self.name}] Attesa TF per localizzare il robot... {e}")
            return py_trees.common.Status.RUNNING

        global _ZONE_CACHE
        if not _ZONE_CACHE:
            for i in range(1, 6):
                filename = f"graphs/area{i}.yaml"
                try:
                    import yaml
                    with open(filename, 'r') as fz:
                        data = yaml.safe_load(fz)
                        if 'center' not in data:
                            data['center'] = {'x': 0.0, 'y': 0.0} 
                        _ZONE_CACHE[f"area{i}"] = data
                except Exception:
                    pass

        if not _ZONE_CACHE:
            self.logger.error(f"[{self.name}] ❌ Nessuna zona caricata! Disattivo ricerca locale.")
            self.blackboard.set(BlackboardKeys.LOCAL_EXPLORATION_PENDING.value, False)
            return py_trees.common.Status.FAILURE

        target_pose = self.blackboard.get(BlackboardKeys.TARGET_POSE.value)
        tx = target_pose.pose.position.x
        ty = target_pose.pose.position.y

        min_center_dist = float('inf')
        best_zone = None
        for z_name, z_data in _ZONE_CACHE.items():
            cx, cy = z_data['center']['x'], z_data['center']['y']
            dist = math.hypot(cx - tx, cy - ty)
            if dist < min_center_dist:
                min_center_dist = dist
                best_zone = z_name

        self.logger.info(f"✅ [{self.name}] ZONA SCELTA: {best_zone}")

        best_zone_graph = _ZONE_CACHE[best_zone].get('graph', {})

        best_node = get_closest_node((rx, ry), best_zone_graph)

        self.blackboard.set("active_zone_name", best_zone)
        self.blackboard.set("active_zone_visited", set())
        self.blackboard.set("current_zone_node_id", best_node)

        pose = PoseStamped()
        pose.header.frame_id = 'map'

        pose.pose.position.x = float(best_zone_graph[best_node]['x'])
        pose.pose.position.y = float(best_zone_graph[best_node]['y'])

        yaw = math.atan2(best_zone_graph[best_node]['y'] - ry, best_zone_graph[best_node]['x'] - rx)
        q = euler_to_quaternion(yaw)
        pose.pose.orientation.x = q[0]
        pose.pose.orientation.y = q[1]
        pose.pose.orientation.z = q[2]
        pose.pose.orientation.w = q[3]
        
        self.blackboard.set(BlackboardKeys.ACTIVE_NAV_GOAL.value, pose)
        publish_graph_state(self.node, getattr(self, 'marker_pub', None), best_zone_graph, set(), best_node)

        return py_trees.common.Status.SUCCESS

class GetNextZoneNode(py_trees.behaviour.Behaviour):
    def __init__(self, name="Calcola_Prossimo_Nodo_Zona"):
        super().__init__(name)
        self.blackboard = py_trees.blackboard.Client(name=self.name)
        self.blackboard.register_key(key=BlackboardKeys.TARGET_POSE.value, access=py_trees.common.Access.READ)
        self.blackboard.register_key(key="active_zone_name", access=py_trees.common.Access.READ)
        self.blackboard.register_key(key="active_zone_visited", access=py_trees.common.Access.READ)
        self.blackboard.register_key(key="active_zone_visited", access=py_trees.common.Access.WRITE)
        self.blackboard.register_key(key="current_zone_node_id", access=py_trees.common.Access.READ)
        self.blackboard.register_key(key="current_zone_node_id", access=py_trees.common.Access.WRITE)
        self.blackboard.register_key(key="active_zone_name", access=py_trees.common.Access.WRITE)
        self.blackboard.register_key(key=BlackboardKeys.LOCAL_EXPLORATION_PENDING.value, access=py_trees.common.Access.WRITE)
        self.blackboard.register_key(key=BlackboardKeys.ACTIVE_NAV_GOAL.value, access=py_trees.common.Access.WRITE)
        self.blackboard.register_key(key="global_exploration_initialized", access=py_trees.common.Access.WRITE)

    def setup(self, **kwargs):
        self.node = kwargs.get('node')
        if self.node:
            self.marker_pub = self.node.create_publisher(MarkerArray, '/local_exploration_graph', 10)
        return True

    def _end_zone(self, status):
        """Funzione di supporto per terminare pulitamente l'esplorazione della zona"""
        self.blackboard.set(BlackboardKeys.LOCAL_EXPLORATION_PENDING.value, False)
        self.blackboard.set("active_zone_name", "") # Resetta per la prossima volta
        self.blackboard.set("global_exploration_initialized", False)
        return status

    def update(self):
        zone_name = self.blackboard.get("active_zone_name")
        visited = self.blackboard.get("active_zone_visited")
        current_id = self.blackboard.get("current_zone_node_id")
        
        global _ZONE_CACHE
        current_graph = _ZONE_CACHE[zone_name].get('graph', {})
        
        visited.add(current_id)
        self.blackboard.set("active_zone_visited", visited)

        if len(visited) >= len(current_graph):
            self.logger.info(f"🏁 [{self.name}] Zona completata. Ritorno Globale.")
            return self._end_zone(py_trees.common.Status.FAILURE)

        successors = current_graph[current_id].get('successors', [])
        unvisited = [n for n in successors if n not in visited]

        next_id = None

        if not unvisited:
            self.logger.info(f"⚠️ [{self.name}] Vicolo cieco in {current_id}. BFS...")
            next_id = self._fallback_bfs(current_id, current_graph, visited)
            if not next_id:
                self.logger.warning(f"❌ [{self.name}] Nessun percorso trovato. Abortisco zona.")
                return self._end_zone(py_trees.common.Status.FAILURE)
        elif len(unvisited) == 1:
            next_id = unvisited[0]
        else:
            next_id = self._select_by_cosine_similarity(current_id, unvisited, current_graph)

        self.blackboard.set("current_zone_node_id", next_id)
        
        curr_x = current_graph[current_id]['x']
        curr_y = current_graph[current_id]['y']
        next_x = current_graph[next_id]['x']
        next_y = current_graph[next_id]['y']
        yaw = math.atan2(next_y - curr_y, next_x - curr_x)

        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.pose.position.x = next_x
        pose.pose.position.y = next_y
        
        q = euler_to_quaternion(yaw)
        pose.pose.orientation.x = q[0]
        pose.pose.orientation.y = q[1]
        pose.pose.orientation.z = q[2]
        pose.pose.orientation.w = q[3]
        
        self.blackboard.set(BlackboardKeys.ACTIVE_NAV_GOAL.value, pose)
        publish_graph_state(self.node, getattr(self, 'marker_pub', None), current_graph, visited, current_id)
        
        return py_trees.common.Status.SUCCESS

    def _select_by_cosine_similarity(self, current_id, unvisited_nodes, graph):
        target_pose = self.blackboard.get(BlackboardKeys.TARGET_POSE.value)
        
        if target_pose is None:
            self.logger.warning(f"[{self.name}] Nessuna posa target salvata. Uso il primo nodo libero.")
            return unvisited_nodes[0]

        q = target_pose.pose.orientation
        target_yaw = get_yaw_from_quaternion(q)

        t_vec_x = math.cos(target_yaw)
        t_vec_y = math.sin(target_yaw)

        curr_x = graph[current_id]['x']
        curr_y = graph[current_id]['y']

        best_node = None
        max_cos_sim = -float('inf')

        self.logger.info(f"🧭 [{self.name}] Bivio a {current_id}. Direzione fuga target: Yaw={math.degrees(target_yaw):.1f}°")

        for succ_id in unvisited_nodes:
            succ_x = graph[succ_id]['x']
            succ_y = graph[succ_id]['y']

            dx = succ_x - curr_x
            dy = succ_y - curr_y
            norm = math.hypot(dx, dy)

            if norm == 0:
                continue

            dx /= norm
            dy /= norm

            cos_sim = (t_vec_x * dx) + (t_vec_y * dy)
            self.logger.info(f"   -> Ramo verso {succ_id}: CosSim = {cos_sim:.3f}")

            if cos_sim > max_cos_sim:
                max_cos_sim = cos_sim
                best_node = succ_id

        self.logger.info(f"🎯 [{self.name}] Scelto {best_node} (Più allineato alla fuga del target, CosSim: {max_cos_sim:.3f})")
        return best_node

    def _fallback_bfs(self, start_id, current_graph, visited):
        from collections import deque
        queue = deque([[start_id]])
        seen = {start_id}
        while queue:
            path = queue.popleft()
            node = path[-1]
            if node not in visited:
                return path[1] 
            for succ in current_graph[node].get('successors', []):
                if succ not in seen:
                    seen.add(succ)
                    queue.append(path + [succ])
        return None