#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import PoseStamped
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
import tf2_geometry_msgs

class CostmapPrinter(Node):
    def __init__(self):
        super().__init__('costmap_printer_node')
        
        # --- SOTTOSCRIZIONE ---
        self.subscription = self.create_subscription(
            OccupancyGrid,
            '/global_costmap/costmap',
            self.costmap_callback,
            10
        )
        self.latest_costmap = None

        # --- SETUP TF2 ---
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # --- TIMER (5 SECONDI) ---
        self.timer = self.create_timer(5.0, self.timer_callback)
        self.get_logger().info("Nodo avviato. In attesa della costmap e dei TF...")

    def costmap_callback(self, msg):
        """Salva l'ultimo messaggio della costmap ricevuto."""
        self.latest_costmap = msg

    def timer_callback(self):
        """Eseguito ogni 5 secondi per calcolare e stampare il costo."""
        if self.latest_costmap is None:
            self.get_logger().warning("Costmap non ancora ricevuta...")
            return

        costmap = self.latest_costmap
        info = costmap.info

        # 1. Definiamo il punto (0, 0) nel frame della mappa globale ('map')
        target_pose = PoseStamped()
        target_pose.header.frame_id = 'map'
        target_pose.header.stamp = rclpy.time.Time().to_msg()
        target_pose.pose.position.x = 0.0
        target_pose.pose.position.y = 0.0
        target_pose.pose.orientation.w = 1.0

        # Identifichiamo il frame della costmap (solitamente 'odom' o 'base_link')
        target_frame = costmap.header.frame_id 

        try:
            # 2. Trasformiamo il punto (0,0) dalla mappa globale al frame della costmap locale
            pose_in_costmap = self.tf_buffer.transform(
                target_pose, 
                target_frame, 
                timeout=rclpy.duration.Duration(seconds=1.0)
            )
            cx = pose_in_costmap.pose.position.x
            cy = pose_in_costmap.pose.position.y
        except Exception as e:
            self.get_logger().error(f"In attesa del TF tra 'map' e '{target_frame}': {e}")
            return

        # 3. Calcoliamo gli indici della griglia (pixel)
        origin_x = info.origin.position.x
        origin_y = info.origin.position.y
        res = info.resolution

        grid_x = int((cx - origin_x) / res)
        grid_y = int((cy - origin_y) / res)

        # 4. Verifichiamo se il punto 0,0 globale rientra nella "finestra" attuale della local costmap
        if grid_x < 0 or grid_x >= info.width or grid_y < 0 or grid_y >= info.height:
            self.get_logger().info("Il punto (0,0) della mappa è attualmente FUORI dalla portata della Local Costmap.")
            return

        # 5. Estraiamo e stampiamo il costo
        idx = grid_y * info.width + grid_x
        cost = costmap.data[idx]
        info = costmap.header.frame_id
        
        # Formattazione dell'output
        if cost == -1:
            status = "SCONOSCIUTO (-1)"
        elif cost >= 90:
            status = f"OSTACOLO LETALE ({cost})"
        else:
            status = f"LIBERO ({cost})"

        self.get_logger().info(f"Costo nel punto (0,0) assoluto -> {status}\n frame_id = {info}")

def main(args=None):
    rclpy.init(args=args)
    node = CostmapPrinter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()