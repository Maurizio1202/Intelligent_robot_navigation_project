#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
import py_trees
import math

from geometry_msgs.msg import PoseStamped
from visualization_msgs.msg import MarkerArray
from behavioral_trees_pkg.blackboard_keys import BlackboardKeys
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
from behavioral_trees_pkg.exploration.exploration_utils import euler_to_quaternion, get_yaw_from_quaternion, publish_graph_state, get_closest_node

# Cache globale per le zone caricate dai file YAML, per evitare ricaricamenti ripetuti durante l'esplorazione locale.
_ZONE_CACHE = {}    

class InitLocalSearch(py_trees.behaviour.Behaviour):

    """
    Nodo del comportamento per l'inizializzazione della ricerca locale.
    Determina la zona più vicina al target perso e seleziona il nodo iniziale per l'esplorazione locale.
    """

    def __init__(self, name="Local Search Initialization"):

        """
        Inizializza il nodo del comportamento e registra le chiavi della blackboard necessarie.
        """

        super().__init__(name)
        self.blackboard = py_trees.blackboard.Client(name=self.name)
        self.blackboard.register_key(key=BlackboardKeys.ACTIVE_ZONE_NAME.value, access=py_trees.common.Access.READ)
        self.blackboard.register_key(key=BlackboardKeys.ACTIVE_ZONE_NAME.value, access=py_trees.common.Access.WRITE)
        self.blackboard.register_key(key=BlackboardKeys.ACTIVE_ZONE_VISITED.value, access=py_trees.common.Access.WRITE)
        self.blackboard.register_key(key=BlackboardKeys.CURRENT_ZONE_NODE_ID.value, access=py_trees.common.Access.WRITE)
        self.blackboard.register_key(key=BlackboardKeys.ACTIVE_NAV_GOAL.value, access=py_trees.common.Access.WRITE)
        self.blackboard.register_key(key=BlackboardKeys.LOCAL_EXPLORATION_PENDING.value, access=py_trees.common.Access.WRITE)
        self.blackboard.register_key(key=BlackboardKeys.TARGET_POSE.value,access=py_trees.common.Access.READ)

        self.tf_buffer = Buffer()
        self.tf_listener = None

    def setup(self, **kwargs):

        """
        Configura il nodo del comportamento, inizializzando il listener TF e il publisher dei marker.
        """

        self.node = kwargs.get('node')
        self.tf_listener = TransformListener(self.tf_buffer, self.node)
        if self.node:
            self.marker_pub = self.node.create_publisher(MarkerArray, '/local_exploration_graph', 10)
        return True

    def update(self):

        """
        Esegue l'aggiornamento del nodo del comportamento, determinando la zona più vicina al target perso e selezionando il nodo iniziale per l'esplorazione locale.
        """

        current_zone = self.blackboard.get(BlackboardKeys.ACTIVE_ZONE_NAME.value)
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

        self.blackboard.set(BlackboardKeys.ACTIVE_ZONE_NAME.value, best_zone)
        self.blackboard.set(BlackboardKeys.ACTIVE_ZONE_VISITED.value, set())
        self.blackboard.set(BlackboardKeys.CURRENT_ZONE_NODE_ID.value, best_node)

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

    """
    Nodo del comportamento per determinare il prossimo nodo da visitare all'interno della zona attuale. 
    Seleziona il nodo successivo in base ai nodi successori non visitati e alla direzione del target perso.
    """
    def __init__(self, name="Get Next Zone Node"):

        """
        Inizializza il nodo del comportamento e registra le chiavi della blackboard necessarie.
        """

        super().__init__(name)
        self.blackboard = py_trees.blackboard.Client(name=self.name)
        self.blackboard.register_key(key=BlackboardKeys.TARGET_POSE.value, access=py_trees.common.Access.READ)
        self.blackboard.register_key(key=BlackboardKeys.ACTIVE_ZONE_NAME.value, access=py_trees.common.Access.READ)
        self.blackboard.register_key(key=BlackboardKeys.ACTIVE_ZONE_VISITED.value, access=py_trees.common.Access.READ)
        self.blackboard.register_key(key=BlackboardKeys.ACTIVE_ZONE_VISITED.value, access=py_trees.common.Access.WRITE)
        self.blackboard.register_key(key=BlackboardKeys.CURRENT_ZONE_NODE_ID.value, access=py_trees.common.Access.READ)
        self.blackboard.register_key(key=BlackboardKeys.CURRENT_ZONE_NODE_ID.value, access=py_trees.common.Access.WRITE)
        self.blackboard.register_key(key=BlackboardKeys.ACTIVE_ZONE_NAME.value, access=py_trees.common.Access.WRITE)
        self.blackboard.register_key(key=BlackboardKeys.LOCAL_EXPLORATION_PENDING.value, access=py_trees.common.Access.WRITE)
        self.blackboard.register_key(key=BlackboardKeys.ACTIVE_NAV_GOAL.value, access=py_trees.common.Access.WRITE)
        self.blackboard.register_key(key=BlackboardKeys.GLOBAL_EXPLORATION_INITIALIZED.value, access=py_trees.common.Access.WRITE)

    def setup(self, **kwargs):

        """
        Configura il nodo del comportamento, inizializzando il publisher dei marker.
        """

        self.node = kwargs.get('node')
        if self.node:
            self.marker_pub = self.node.create_publisher(MarkerArray, '/local_exploration_graph', 10)
        return True

    def _end_zone(self, status):

        """
        Termina l'esplorazione della zona attuale, resettando le chiavi della blackboard e pubblicando lo stato finale del grafo.
        """

        self.blackboard.set(BlackboardKeys.LOCAL_EXPLORATION_PENDING.value, False)
        self.blackboard.set(BlackboardKeys.ACTIVE_ZONE_NAME.value, "")
        self.blackboard.set(BlackboardKeys.GLOBAL_EXPLORATION_INITIALIZED.value, False)
        return status

    def update(self):

        """
        Esegue l'aggiornamento del nodo del comportamento, determinando il prossimo nodo da visitare all'interno della zona attuale.
        Seleziona il nodo successivo in base ai nodi successori non visitati e alla direzione del target perso.
        """

        zone_name = self.blackboard.get(BlackboardKeys.ACTIVE_ZONE_NAME.value)
        visited = self.blackboard.get(BlackboardKeys.ACTIVE_ZONE_VISITED.value)
        current_id = self.blackboard.get(BlackboardKeys.CURRENT_ZONE_NODE_ID.value)

        global _ZONE_CACHE
        current_graph = _ZONE_CACHE[zone_name].get('graph', {})
        
        visited.add(current_id)
        self.blackboard.set(BlackboardKeys.ACTIVE_ZONE_VISITED.value, visited)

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

        self.blackboard.set(BlackboardKeys.CURRENT_ZONE_NODE_ID.value, next_id)
        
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

        """
        Seleziona il nodo successivo tra i nodi non visitati in base alla massima similarità coseno con la direzione del target perso.
        """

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

        """
        Esegue una ricerca in ampiezza (BFS) per trovare il percorso più breve verso il nodo non visitato più vicino.
        """
        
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