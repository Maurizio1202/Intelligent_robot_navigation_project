import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage, CameraInfo
from std_msgs.msg import Bool
from geometry_msgs.msg import PoseStamped
from cv_bridge import CvBridge
import cv2
import math

# Import per la gestione delle trasformazioni (TF2)
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
import tf2_geometry_msgs  # Cruciale: registra i tipi di TF2 per PoseStamped

class TargetDetector(Node):
    def __init__(self):
        super().__init__('target_detector')
        
        # --- PARAMETRI FISICI ---
        self.marker_size_meters = 0.15  
        self.safe_distance_meters = 0.8  # Distanza per non bucare la costmap
        
        # Parametri telecamera (verranno sovrascritti dinamicamente da CameraInfo)
        self.fx = None
        self.cx = None
        self.camera_frame_id = 'oakd_rgb_camera_optical_frame'
        
        # Sottoscrizione Camera Info
        self.info_sub = self.create_subscription(
            CameraInfo,
            '/oakd/rgb/preview/camera_info',
            self.camera_info_callback,
            10
        )
        
        # Publisher
        self.detected_pub = self.create_publisher(Bool, '/target_detected_status', 10)
        self.pose_pub = self.create_publisher(PoseStamped, '/target_pose_global', 10)
        
        # Sottoscrizione alle immagini
        self.camera_topic = '/oakd/rgb/preview/image_raw/compressed'
        self.subscription = self.create_subscription(
            CompressedImage,
            self.camera_topic,
            self.image_callback,
            10
        )

        self.bridge = CvBridge()
        self.is_target_visible = False 
        
        # Inizializzazione TF2
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        
        # Inizializzazione ArUco
        if hasattr(cv2.aruco, 'Dictionary_get'):
            self.aruco_dict = cv2.aruco.Dictionary_get(cv2.aruco.DICT_4X4_50)
            self.aruco_params = cv2.aruco.DetectorParameters_create()
        else:
            self.aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
            self.aruco_params = cv2.aruco.DetectorParameters()
            
        self.get_logger().info('Nodo Visione avviato. In attesa di CameraInfo...')

    def camera_info_callback(self, msg):
        """Estrae dinamicamente la lunghezza focale e il centro dalla matrice intrinseca 'k'."""
        self.fx = msg.k[0]
        self.cx = msg.k[2]
        self.camera_frame_id = msg.header.frame_id

    def image_callback(self, msg):
        if self.fx is None:
            # Aspettiamo che arrivi il primo pacchetto camera_info prima di fare matematica
            return

        try:
            cv_image = self.bridge.compressed_imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f"Errore decompressione: {e}")
            return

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
            cv2.aruco.drawDetectedMarkers(cv_image, corners, ids)
            
            # --- MATEMATICA: Da Pixel a Metri (Frame Telecamera) ---
            c = corners[0][0]
            center_x_pixel = float(c[:, 0].mean())
            
            width_top    = abs(c[1][0] - c[0][0])
            width_bottom = abs(c[2][0] - c[3][0])
            pixel_width  = float((width_top + width_bottom) / 2.0)
            
            if pixel_width > 0:
                distance_z = (self.marker_size_meters * self.fx) / pixel_width
                offset_x = (center_x_pixel - self.cx) * (distance_z / self.fx)
                
                # 1. Creiamo la posa nel Frame Ottico
                pose_optical = PoseStamped()
                # FIX CRITICO: Forziamo il timestamp a 0 per prendere l'ultima trasformazione valida,
                # ignorando il ritardo di sincronizzazione tra telecamera e odometria.
                pose_optical.header.stamp = rclpy.time.Time().to_msg()
                pose_optical.header.frame_id = self.camera_frame_id
                
                pose_optical.pose.position.x = offset_x
                pose_optical.pose.position.y = 0.0 
                pose_optical.pose.position.z = distance_z
                pose_optical.pose.orientation.w = 1.0
                
                try:
                    # 2. Lasciamo che TF2 trasformi usando i dati più recenti disponibili
                    target_global = self.tf_buffer.transform(pose_optical, 'map')
                    
                    # 3. Calcoliamo la distanza di sicurezza
                    transform_robot = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
                    rx = transform_robot.transform.translation.x
                    ry = transform_robot.transform.translation.y
                    
                    tx = target_global.pose.position.x
                    ty = target_global.pose.position.y
                    
                    # Angolo dal robot al target
                    angle_to_target = math.atan2(ty - ry, tx - rx)
                    
                    safe_x = tx - (self.safe_distance_meters * math.cos(angle_to_target))
                    safe_y = ty - (self.safe_distance_meters * math.sin(angle_to_target))
                    
                    target_global.pose.position.x = safe_x
                    target_global.pose.position.y = safe_y
                    target_global.pose.position.z = 0.0
                    
                    target_global.pose.orientation.x = 0.0
                    target_global.pose.orientation.y = 0.0
                    target_global.pose.orientation.z = math.sin(angle_to_target / 2.0)
                    target_global.pose.orientation.w = math.cos(angle_to_target / 2.0)
                    
                    # Aggiorniamo il timestamp al "presente" per accontentare Nav2
                    target_global.header.stamp = self.get_clock().now().to_msg()
                    
                    self.get_logger().info(
                        f"Z_stimato={distance_z:.2f}m | "
                        f"Goal Sicuro=({safe_x:.2f}, {safe_y:.2f})"
                    )
                    
                    self.pose_pub.publish(target_global)
                    
                except TransformException as ex:
                    self.get_logger().warning(f"TF Error: {ex}")
        else:
            if self.is_target_visible:
                self.get_logger().warn("⚠️ Target Perso!")
                self.is_target_visible = False
            detected_msg.data = False

        self.detected_pub.publish(detected_msg)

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