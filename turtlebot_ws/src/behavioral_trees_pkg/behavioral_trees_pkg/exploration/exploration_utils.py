#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import math
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import ColorRGBA
from geometry_msgs.msg import Point

def euler_to_quaternion(yaw, pitch=0, roll=0):
    qx = math.sin(roll/2) * math.cos(pitch/2) * math.cos(yaw/2) - math.cos(roll/2) * math.sin(pitch/2) * math.sin(yaw/2)
    qy = math.cos(roll/2) * math.sin(pitch/2) * math.cos(yaw/2) + math.sin(roll/2) * math.cos(pitch/2) * math.sin(yaw/2)
    qz = math.cos(roll/2) * math.cos(pitch/2) * math.sin(yaw/2) - math.sin(roll/2) * math.sin(pitch/2) * math.cos(yaw/2)
    qw = math.cos(roll/2) * math.cos(pitch/2) * math.cos(yaw/2) + math.sin(roll/2) * math.sin(pitch/2) * math.sin(yaw/2)
    return [qx, qy, qz, qw]

def get_yaw_from_quaternion(q):
    """Semplice conversione quaternione -> yaw per la Similarità Coseno"""
    siny_cosp = 2 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)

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