#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PointStamped, Point
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import ColorRGBA
import yaml
import threading
import sys

# Apri RViz2. Nel pannello di sinistra, clicca su 
# Add -> seleziona la scheda By Topic 
# -> trova /graph_markers e aggiungi il display MarkerArray.

class GraphBuilder(Node):
    def __init__(self):
        super().__init__('graph_builder')
        
        # Sottoscrizione al click di RViz2
        self.sub = self.create_subscription(PointStamped, '/clicked_point', self.click_callback, 10)
        
        # Publisher per i marker grafici su RViz2
        self.marker_pub = self.create_publisher(MarkerArray, '/graph_markers', 10)
        
        self.graph = {}
        self.node_count = 0
        
        self.get_logger().info("=== STRUMENTO COSTRUZIONE GRAFO DIRETTO ===")
        self.get_logger().info("1. Clicca 'Publish Point' su RViz2 per aggiungere un nodo.")
        self.get_logger().info("2. Comandi da terminale: 'edge n1 n2' (Crea arco DA n1 A n2)")
        self.get_logger().info("   (Per il doppio senso usa anche 'edge n2 n1')")
        self.get_logger().info("3. Altri comandi: 'save' | 'list' | 'exit'")
        self.get_logger().info("============================================")

    def click_callback(self, msg):
        self.node_count += 1
        node_id = f"n{self.node_count}"
        
        self.graph[node_id] = {
            'x': float(msg.point.x),
            'y': float(msg.point.y),
            'successors': [],
            'predecessors': []
        }
        print(f"\n[NODO AGGIUNTO] -> {node_id}: x={msg.point.x:.2f}, y={msg.point.y:.2f}")
        self.publish_markers()

    def add_edge(self, n1, n2):
        if n1 in self.graph and n2 in self.graph:
            # Aggiungi n2 ai successori di n1
            if n2 not in self.graph[n1]['successors']:
                self.graph[n1]['successors'].append(n2)
            # Aggiungi n1 ai predecessori di n2
            if n1 not in self.graph[n2]['predecessors']:
                self.graph[n2]['predecessors'].append(n1)
                
            print(f"[ARCO DIRETTO AGGIUNTO] -> {n1} ---> {n2}")
            self.publish_markers()
        else:
            print("[ERRORE] Uno o entrambi i nodi specificati non esistono!")

    def publish_markers(self):
        marker_array = MarkerArray()
        idx = 0
        
        for node_id, data in self.graph.items():
            # 1. Marker Sfera per il Nodo
            sphere = Marker()
            sphere.header.frame_id = "map"
            sphere.header.stamp = self.get_clock().now().to_msg()
            sphere.ns = "nodes"
            sphere.id = idx
            sphere.type = Marker.SPHERE
            sphere.action = Marker.ADD
            sphere.pose.position.x = data['x']
            sphere.pose.position.y = data['y']
            sphere.pose.position.z = 0.1
            sphere.pose.orientation.w = 1.0
            sphere.scale.x, sphere.scale.y, sphere.scale.z = 0.30, 0.30, 0.30
            sphere.color = ColorRGBA(r=0.0, g=1.0, b=0.0, a=1.0) # Verde
            marker_array.markers.append(sphere)
            idx += 1
            
            # 2. Marker Testo per identificare il Nodo su RViz2
            text = Marker()
            text.header.frame_id = "map"
            text.header.stamp = self.get_clock().now().to_msg()
            text.ns = "labels"
            text.id = idx
            text.type = Marker.TEXT_VIEW_FACING
            text.action = Marker.ADD
            text.pose.position.x = data['x']
            text.pose.position.y = data['y']
            text.pose.position.z = 0.4
            text.pose.orientation.w = 1.0
            text.scale.z = 0.3
            text.text = node_id
            text.color = ColorRGBA(r=0.0, g=0.0, b=0.0, a=1.0) # Nero
            marker_array.markers.append(text)
            idx += 1

            # 3. Frecce per gli Archi Diretti (Successori)
            for succ in data['successors']:
                arrow = Marker()
                arrow.header.frame_id = "map"
                arrow.header.stamp = self.get_clock().now().to_msg()
                arrow.ns = "edges"
                arrow.id = idx
                arrow.type = Marker.ARROW
                arrow.action = Marker.ADD
                arrow.pose.orientation.w = 1.0
                arrow.scale.x = 0.05 # Spessore albero freccia
                arrow.scale.y = 0.1  # Larghezza punta freccia
                arrow.scale.z = 0.1  # Lunghezza punta freccia
                arrow.color = ColorRGBA(r=0.0, g=0.5, b=1.0, a=0.8) # Azzurro
                
                p_start = Point()
                p_start.x, p_start.y, p_start.z = data['x'], data['y'], 0.1
                p_end = Point()
                p_end.x, p_end.y, p_end.z = self.graph[succ]['x'], self.graph[succ]['y'], 0.1
                
                arrow.points = [p_start, p_end]
                marker_array.markers.append(arrow)
                idx += 1

        self.marker_pub.publish(marker_array)

    def save_graph(self, filename="graph.yaml"):
        output = {"graph": self.graph}
        with open(filename, 'w') as f:
            yaml.dump(output, f, default_flow_style=False)
        print(f"[SALVATO] Grafo scritto con successo in: {filename}")

def console_loop(node):
    while rclpy.ok():
        try:
            cmd = input("\nInserisci comando > ").strip().split()
            if not cmd: continue
            
            if cmd[0] == "edge" and len(cmd) == 3:
                node.add_edge(cmd[1], cmd[2])
            elif cmd[0] == "save":
                node.save_graph()
            elif cmd[0] == "list":
                print("\n--- Stato Attuale del Grafo ---")
                for k, v in node.graph.items():
                    print(f"{k}: Successori -> {v['successors']} | Predecessori -> {v['predecessors']}")
            elif cmd[0] == "exit":
                break
            else:
                print("Comando sconosciuto. Usa: 'edge n1 n2', 'save', 'list' o 'exit'")
        except KeyboardInterrupt:
            break
    sys.exit(0)

def main():
    rclpy.init()
    node = GraphBuilder()
    threading.Thread(target=console_loop, args=(node,), daemon=True).start()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()