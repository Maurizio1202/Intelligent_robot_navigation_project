import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Bool
from geometry_msgs.msg import PoseStamped
from cv_bridge import CvBridge
import cv2
import math

# Import per la gestione delle trasformazioni di coordinate (TF2)
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

class TargetDetector(Node):
    def __init__(self):
        super().__init__('target_detector')
        
        # --- PARAMETRI FISICI ---
        self.marker_size_meters = 0.15  
        self.focal_length = 584.559       
        self.safe_distance_meters = 0.8  # Distanza di sicurezza dalla persona per non bucare la costmap
        
        # Publisher compatibili con il Behavior Tree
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
        
        # Inizializzazione della libreria TF2 per convertire i frame da base_link a map
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        
        # Inizializzazione ArUco
        if hasattr(cv2.aruco, 'Dictionary_get'):
            self.aruco_dict = cv2.aruco.Dictionary_get(cv2.aruco.DICT_4X4_50)
            self.aruco_params = cv2.aruco.DetectorParameters_create()
        else:
            self.aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
            self.aruco_params = cv2.aruco.DetectorParameters()
            
        self.get_logger().info('Nodo Visione con supporto TF2 Globale avviato.')

    def image_callback(self, msg):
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
            center_x = float(c[:, 0].mean())
            img_center_x = 373.075
            pixel_width = float(abs(c[0][0] - c[1][0]))
            
            if pixel_width > 0:
                distance_z = (self.marker_size_meters * self.focal_length) / pixel_width
                offset_x = (center_x - img_center_x) * (distance_z / self.focal_length)
                
                # In coordinate base_link: x_bl è in avanti, y_bl è a sinistra
                x_bl = distance_z
                y_bl = -offset_x
                
                # --- CALCOLO DELL'OFFSET DI SICUREZZA (In base_link) ---
                total_distance = math.sqrt(x_bl**2 + y_bl**2)
                
                # Creiamo la posa locale che vogliamo far raggiungere al robot
                pose_local = PoseStamped()
                pose_local.header.stamp = self.get_clock().now().to_msg()
                pose_local.header.frame_id = 'base_link'
                
                if total_distance > self.safe_distance_meters:
                    # Calcoliamo il punto di sosta scalando il vettore verso il robot
                    scale_factor = (total_distance - self.safe_distance_meters) / total_distance
                    pose_local.pose.position.x = x_bl * scale_factor
                    pose_local.pose.position.y = y_bl * scale_factor
                else:
                    # Se la persona è già a meno di 80cm, il goal coincide con la posizione del robot (Stop)
                    pose_local.pose.position.x = 0.0
                    pose_local.pose.position.y = 0.0
                
                pose_local.pose.position.z = 0.0
                pose_local.pose.orientation.w = 1.0
                
                # --- TRASFORMAZIONE TF2: Da base_link a map ---
                try:
                    # Chiediamo a TF la trasformazione geometrica aggiornata alla mappa globale
                    transform = self.tf_buffer.lookup_transform(
                        'map', 
                        'base_link', 
                        rclpy.time.Time() # Prende l'ultima trasformazione disponibile
                    )
                    
                    # Estraiamo i dati di traslazione e rotazione (quattrnione) della mappa
                    tx = transform.transform.translation.x
                    ty = transform.transform.translation.y
                    
                    qx = transform.transform.rotation.x
                    qy = transform.transform.rotation.y
                    qz = transform.transform.rotation.z
                    qw = transform.transform.rotation.w
                    
                    # Calcoliamo l'angolo di imbardata (Yaw) del robot nella mappa dalle componenti del quaternione
                    yaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
                    
                    # Ruotiamo e trasliamo il punto locale per portarlo nelle coordinate assolute della mappa
                    pose_global = PoseStamped()
                    pose_global.header.stamp = pose_local.header.stamp
                    pose_global.header.frame_id = 'map'
                    
                    pose_global.pose.position.x = tx + (pose_local.pose.position.x * math.cos(yaw) - pose_local.pose.position.y * math.sin(yaw))
                    pose_global.pose.position.y = ty + (pose_local.pose.position.x * math.sin(yaw) + pose_local.pose.position.y * math.cos(yaw))
                    pose_global.pose.position.z = 0.0
                    
                    # --- FIX: CALCOLO DELL'ORIENTAMENTO CORRETTO (GUARDARE IL TARGET) ---
                    # 1. Calcoliamo l'angolo relativo della persona rispetto al robot (in radianti)
                    angle_to_target = math.atan2(pose_local.pose.position.y, pose_local.pose.position.x)
                    
                    # 2. L'orientamento finale assoluto sulla mappa è l'orientamento attuale del robot + l'angolo verso il target
                    goal_yaw = yaw + angle_to_target
                    
                    # 3. Convertiamo il nuovo angolo (goal_yaw) in un quaternione valido per Nav2
                    pose_global.pose.orientation.x = 0.0
                    pose_global.pose.orientation.y = 0.0
                    pose_global.pose.orientation.z = math.sin(goal_yaw / 2.0)
                    pose_global.pose.orientation.w = math.cos(goal_yaw / 2.0)
                    
                    # Pubblichiamo la posa globale sulla Blackboard tramite il topic dedicato
                    self.pose_pub.publish(pose_global)
                    
                except TransformException as ex:
                    self.get_logger().warning(f"Impossibile trasformare le coordinate in 'map': {ex}")
        else:
            if self.is_target_visible:
                self.get_logger().warn("⚠️ Target Perso!")
                self.is_target_visible = False
            detected_msg.data = False

        self.detected_pub.publish(detected_msg)

        # Finestra di debug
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