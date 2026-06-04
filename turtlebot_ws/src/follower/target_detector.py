import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Bool
from geometry_msgs.msg import Point
from cv_bridge import CvBridge
import cv2

class TargetDetector(Node):
    def __init__(self):
        super().__init__('target_detector')
        
        # Publisher
        self.publisher_ = self.create_publisher(Bool, 'target_detected', 10)
        
        # Subscriber al topic compresso
        self.camera_topic = '/oakd/rgb/preview/image_raw/compressed'
        self.subscription = self.create_subscription(
            CompressedImage,
            self.camera_topic,
            self.image_callback,
            10
        )
        
        self.pos_publisher = self.create_publisher(Point, 'target_position', 10)

        self.bridge = CvBridge()
        
        # --- GESTIONE COMPATIBILITÀ VERSIONI OPENCV ---
        
        # 1. Inizializzazione Dizionario ArUco
        if hasattr(cv2.aruco, 'Dictionary_get'):
            # Per versioni OpenCV < 4.7.0
            self.aruco_dict = cv2.aruco.Dictionary_get(cv2.aruco.DICT_4X4_50)
        else:
            # Per versioni OpenCV >= 4.7.0
            self.aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
            
        # 2. Inizializzazione Parametri Detector
        if hasattr(cv2.aruco, 'DetectorParameters_create'):
            # Per versioni OpenCV < 4.7.0
            self.aruco_params = cv2.aruco.DetectorParameters_create()
        else:
            # Per versioni OpenCV >= 4.7.0
            self.aruco_params = cv2.aruco.DetectorParameters()
            
        # ----------------------------------------------
        
        self.get_logger().info('Nodo target_detector avviato (compatibilità OpenCV gestita). In attesa di immagini...')

    def image_callback(self, msg):
        try:
            # Decompressione dell'immagine
            cv_image = self.bridge.compressed_imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f"Errore nella decompressione dell'immagine: {e}")
            return

        # --- Rilevamento dell'ArUco marker ---
        if hasattr(cv2.aruco, 'ArucoDetector'):
            # Per versioni OpenCV >= 4.7.0
            detector = cv2.aruco.ArucoDetector(self.aruco_dict, self.aruco_params)
            corners, ids, rejected = detector.detectMarkers(cv_image)
        else:
            # Per versioni OpenCV < 4.7.0
            corners, ids, rejected = cv2.aruco.detectMarkers(cv_image, self.aruco_dict, parameters=self.aruco_params)

        # Creazione e pubblicazione del messaggio
        detected_msg = Bool()

        if ids is not None and len(ids) > 0:
            detected_msg.data = True
            
            # Calcolo del centro del primo marker rilevato
            c = corners[0][0]
            center_x = float(c[:, 0].mean())
            center_y = float(c[:, 1].mean())
            
            # Calcolo della larghezza (approssimativa) per la distanza
            width = float(abs(c[0][0] - c[1][0])) 

            pos_msg = Point()
            pos_msg.x = center_x
            pos_msg.y = center_y
            pos_msg.z = width
            self.pos_publisher.publish(pos_msg)
        else:
            detected_msg.data = False

        self.publisher_.publish(detected_msg)

        
def main(args=None):
    rclpy.init(args=args)
    target_detector = TargetDetector()
    
    try:
        rclpy.spin(target_detector)
    except KeyboardInterrupt:
        pass
    finally:
        target_detector.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()