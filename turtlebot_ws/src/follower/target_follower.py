import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point, Twist
from std_msgs.msg import Bool

class TargetFollower(Node):
    def __init__(self):
        super().__init__('target_follower')
        
        # Sottoscrizioni
        self.create_subscription(Point, 'target_position', self.position_callback, 10)
        self.create_subscription(Bool, 'target_detected', self.detection_callback, 10)
        
        # Publisher per muovere il TurtleBot4
        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        
        # Parametri di controllo (da calibrare)
        self.target_visible = False
        self.image_width = 640.0  # Larghezza tipica dello stream OAK-D preview
        self.goal_x = self.image_width / 2.0
        self.goal_width = 80.0    # Larghezza target del marker (distanza desiderata)
        
        # Guadagni Proporzionali
        self.kp_angular = 0.002   # Velocità di rotazione basata sull'errore X
        self.kp_linear = 0.01     # Velocità di avanzamento basata sull'errore di distanza
        
        self.get_logger().info('Nodo target_follower pronto.')

    def detection_callback(self, msg):
        self.target_visible = msg.data

    def position_callback(self, msg):
        twist = Twist()

        if self.target_visible:
            # 1. Errore Angolare (Centratura)
            # Se x > goal_x, l'errore è positivo -> ruota a destra (vel angolare negativa)
            error_x = msg.x - self.goal_x
            twist.angular.z = -self.kp_angular * error_x
            
            # 2. Errore Lineare (Distanza)
            # Se la larghezza è piccola, il target è lontano -> avanza
            error_dist = self.goal_width - msg.z
            twist.linear.x = self.kp_linear * error_dist
            
            # Limiti di sicurezza
            twist.linear.x = min(0.5, max(-0.2, twist.linear.x)) 
            
            self.get_logger().info(f"Inseguimento: ErrX={error_x:.2f}, Width={msg.z:.2f}", throttle_duration_sec=1.0)
        else:
            # Se non vedo il target, mi fermo
            twist.linear.x = 0.0
            twist.angular.z = 0.0
            
        self.cmd_vel_pub.publish(twist)

def main(args=None):
    rclpy.init(args=args)
    node = TargetFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()