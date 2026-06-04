import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Bool
from geometry_msgs.msg import PoseStamped
from cv_bridge import CvBridge
import cv2
import math

class TargetDetector(Node):
    def __init__(self):
        super().__init__('target_detector')
        
        # --- PARAMETRI FISICI (Modificali se necessario) ---
        self.marker_size_meters = 0.15  # 15 cm, misura il lato del quadrato nero del tuo foglio!
        self.focal_length = 584.559       # Lunghezza focale approssimativa della OAK-D preview
        
        # Publisher compatibili con il nostro Behavior Tree
        self.detected_pub = self.create_publisher(Bool, '/target_detected_status', 10)
        self.pose_pub = self.create_publisher(PoseStamped, '/target_pose_global', 10)
        
        # Subscriber al topic compresso
        self.camera_topic = '/oakd/rgb/preview/image_raw/compressed'
        self.subscription = self.create_subscription(
            CompressedImage,
            self.camera_topic,
            self.image_callback,
            10
        )

        self.bridge = CvBridge()
        self.is_target_visible = False # Per log puliti
        
        # Inizializzazione ArUco (Compatibilità OpenCV)
        if hasattr(cv2.aruco, 'Dictionary_get'):
            self.aruco_dict = cv2.aruco.Dictionary_get(cv2.aruco.DICT_4X4_50)
            self.aruco_params = cv2.aruco.DetectorParameters_create()
        else:
            self.aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
            self.aruco_params = cv2.aruco.DetectorParameters()
            
        self.get_logger().info('Nodo Visione Custom avviato. In attesa di immagini...')

    def image_callback(self, msg):
        try:
            cv_image = self.bridge.compressed_imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f"Errore decompressione: {e}")
            return

        # Rilevamento ArUco
        if hasattr(cv2.aruco, 'ArucoDetector'):
            detector = cv2.aruco.ArucoDetector(self.aruco_dict, self.aruco_params)
            corners, ids, rejected = detector.detectMarkers(cv_image)
        else:
            corners, ids, rejected = cv2.aruco.detectMarkers(cv_image, self.aruco_dict, parameters=self.aruco_params)

        detected_msg = Bool()

        if ids is not None and len(ids) > 0:
            if not self.is_target_visible:
                self.get_logger().info("🎯 Target Rilevato!")
                self.is_target_visible = True
                
            detected_msg.data = True
            
            # Disegna un quadrato verde attorno al marker per il debug visivo
            cv2.aruco.drawDetectedMarkers(cv_image, corners, ids)
            
            # --- MATEMATICA: Da Pixel a Metri ---
            c = corners[0][0]
            center_x = float(c[:, 0].mean())
            img_center_x = 373.075
            
            # Larghezza in pixel
            pixel_width = float(abs(c[0][0] - c[1][0]))
            
            # Calcolo Distanza (Z) e Spostamento Laterale (X) rispetto alla telecamera
            if pixel_width > 0:
                distance_z = (self.marker_size_meters * self.focal_length) / pixel_width
                offset_x = (center_x - img_center_x) * (distance_z / self.focal_length)
                
                # Creazione del messaggio Pose per Nav2
                pose_msg = PoseStamped()
                pose_msg.header.stamp = self.get_clock().now().to_msg()
                
                # TRUCCO MAGICO: Diciamo a Nav2 che queste coordinate sono relative al robot (base_link).
                # Nav2 le trasformerà automaticamente nella mappa globale!
                pose_msg.header.frame_id = 'base_link' 
                
                # In ROS, rispetto al robot, la X è dritta in avanti e la Y è a sinistra
                pose_msg.pose.position.x = distance_z  # Vai dritto di tot metri
                pose_msg.pose.position.y = -offset_x   # Spostati lateralmente
                pose_msg.pose.position.z = 0.0
                
                # Orientamento piatto
                pose_msg.pose.orientation.w = 1.0
                
                self.pose_pub.publish(pose_msg)
        else:
            if self.is_target_visible:
                self.get_logger().warn("⚠️ Target Perso!")
                self.is_target_visible = False
            detected_msg.data = False

        self.detected_pub.publish(detected_msg)

        # --- DEBUG VISIVO ---
        # Mostra una finestra sul tuo PC con quello che vede il robot
        cv2.imshow("TurtleBot 4 Camera View", cv_image)
        cv2.waitKey(1)

def main(args=None):
    rclpy.init(args=args)
    node = TargetDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()