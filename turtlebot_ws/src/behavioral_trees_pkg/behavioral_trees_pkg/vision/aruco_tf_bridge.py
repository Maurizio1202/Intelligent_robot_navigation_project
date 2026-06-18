import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage, CameraInfo
from std_msgs.msg import Bool
from geometry_msgs.msg import PoseStamped
from cv_bridge import CvBridge
import cv2
import math
import tf2_geometry_msgs

from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
from behavioral_trees_pkg.vision.target_tracker import TargetTracker

class TargetDetector(Node):
    def __init__(self):
        super().__init__('target_detector')

        # --- PARAMETRI FISICI ---
        self.marker_size_meters = 0.18 # Dimensione reale del marker ArUco (in metri)

        # Parametri telecamera — sovrascritti dinamicamente da CameraInfo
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
        self.pose_pub     = self.create_publisher(PoseStamped, '/target_pose_global', 10)

        # Sottoscrizione immagini
        from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
        camera_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.subscription = self.create_subscription(
            CompressedImage,
            '/oakd/rgb/preview/image_raw/compressed',
            self.image_callback,
            camera_qos
        )

        self.bridge = CvBridge()
        self.is_target_visible = False

        self.target_lost_tolerance = 3.0
        self.last_seen_time = self.get_clock().now()
        # TF2
        self.tf_buffer   = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Kalman Filter
        self.tracker = TargetTracker(process_variance=0.5, measurement_variance=0.05)
        
        self.target_state = "LOST"
        self.occlusion_start_time = None
        self.PREDICTION_DELAY = 2.0
        self.MAX_OCCLUSION_TIME = 10.0
        
        # Variabili per memorizzare l'ultimo punto stabile
        self.last_filtered_x = None
        self.last_filtered_y = None

        # ArUco
        if hasattr(cv2.aruco, 'Dictionary_get'):
            self.aruco_dict   = cv2.aruco.Dictionary_get(cv2.aruco.DICT_4X4_50)
            self.aruco_params = cv2.aruco.DetectorParameters_create()
        else:
            self.aruco_dict   = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
            self.aruco_params = cv2.aruco.DetectorParameters()

        self.get_logger().info('Nodo Visione avviato. In attesa di CameraInfo...')

    def camera_info_callback(self, msg):
        """Estrae fx e cx dalla matrice intrinseca K."""
        self.fx = msg.k[0]
        self.cx = msg.k[2]
        self.camera_frame_id = msg.header.frame_id
        # self.get_logger().info(f"Camera frame: {self.camera_frame_id} | fx={self.fx:.1f} cx={self.cx:.1f}")

    def image_callback(self, msg):
        if self.fx is None:
            return  # CameraInfo non ancora ricevuta

        try:
            cv_image = self.bridge.compressed_imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f"Errore decompressione: {e}")
            return

        if hasattr(cv2.aruco, 'ArucoDetector'):
            detector = cv2.aruco.ArucoDetector(self.aruco_dict, self.aruco_params)
            corners, ids, _ = detector.detectMarkers(cv_image)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(
                cv_image, self.aruco_dict, parameters=self.aruco_params
            )

        current_time = self.get_clock().now()
        current_time_sec = current_time.nanoseconds / 1e9
        
        # Variabile per comunicare con il Behavior Tree
        is_target_active = False 

        # ==========================================
        # CASO A: TARGET RILEVATO DALLA TELECAMERA
        # ==========================================
        if ids is not None and len(ids) > 0:
            cv2.aruco.drawDetectedMarkers(cv_image, corners, ids)
            
            # --- 1. Calcolo coordinate grezze (Ottico) ---
            c = corners[0][0]
            center_x_pixel = float(c[:, 0].mean())
            width_top    = abs(c[1][0] - c[0][0])
            width_bottom = abs(c[2][0] - c[3][0])
            pixel_width  = float((width_top + width_bottom) / 2.0)

            if pixel_width > 0:
                img_w = cv_image.shape[1]
                real_cx = img_w / 2.0
                scale_factor = img_w / (self.cx * 2.0) if self.cx and self.cx > 0 else 1.0
                real_fx = self.fx * scale_factor

                distance_z = (self.marker_size_meters * real_fx) / pixel_width
                offset_x   = (center_x_pixel - real_cx) * (distance_z / real_fx)

                pose_optical = PoseStamped()
                pose_optical.header.stamp = rclpy.time.Time().to_msg()
                pose_optical.header.frame_id = self.camera_frame_id
                pose_optical.pose.position.x = offset_x
                pose_optical.pose.position.y = 0.0
                pose_optical.pose.position.z = distance_z
                pose_optical.pose.orientation.w = 1.0

                try:
                    # --- 2. Trasformazione in Mappa (Raw Data) ---
                    target_global = self.tf_buffer.transform(pose_optical, 'map')
                    raw_x = target_global.pose.position.x
                    raw_y = target_global.pose.position.y
                    
                    # --- 3. AGGIORNAMENTO FILTRO DI KALMAN ---
                    pred_x, pred_y = self.tracker.update(raw_x, raw_y, current_time_sec)
                    
                    # Salva l'ultima posizione valida da usare in caso di occlusione
                    self.last_filtered_x = pred_x
                    self.last_filtered_y = pred_y
                    
                    # Logica di transizione stato
                    if self.target_state != "VISIBLE":
                        self.get_logger().info("🎯 Target (Ri)Acquisito Visivamente! Kalman in Update.")
                    
                    self.target_state = "VISIBLE"
                    self.occlusion_start_time = None
                    is_target_active = True
                    
                    # --- 4. Pubblicazione Posa Filtrata ---
                    self._publish_global_pose(pred_x, pred_y, current_time)

                except TransformException as ex:
                    self.get_logger().warning(f"TF Error: {ex}")

        # ==========================================
        # CASO B: TARGET OCCLUSO / PERSO
        # ==========================================
        else:
            if self.target_state == "VISIBLE":
                # Il target è appena scomparso
                self.target_state = "OCCLUDED"
                self.occlusion_start_time = current_time_sec
                self.get_logger().warn(f"⚠️ Target scomparso. Fase di attesa statica di {self.PREDICTION_DELAY}s...")

            if self.target_state == "OCCLUDED":
                elapsed = current_time_sec - self.occlusion_start_time
                
                if elapsed < self.MAX_OCCLUSION_TIME:
                    is_target_active = True # Mantiene l'inseguimento attivo nel BT
                    
                    # SOTTO-FASE 1: Primi 2 secondi -> Mantieni l'ultima posizione nota (Filtro fermo)
                    if elapsed <= self.PREDICTION_DELAY:
                        if self.last_filtered_x is not None and self.last_filtered_y is not None:
                            self.get_logger().info(f"⏳ Attesa ({elapsed:.1f}s/{self.PREDICTION_DELAY}s). Nav2 continua sull'ultimo punto noto.")
                            self._publish_global_pose(self.last_filtered_x, self.last_filtered_y, current_time)
                    
                    # SOTTO-FASE 2: Dopo i 2 secondi -> Fai partire la predizione cinetica di Kalman
                    else:
                        pred_pos = self.tracker.predict(current_time_sec)
                        if pred_pos:
                            pred_x, pred_y = pred_pos
                            vx, vy = self.tracker.get_velocity()
                            self.get_logger().info(f"👻 Inseguendo il Fantasma (Predizione Kalman attiva): X={pred_x:.2f}, Y={pred_y:.2f} | Vel: {math.hypot(vx, vy):.2f}m/s")
                            self._publish_global_pose(pred_x, pred_y, current_time)
                else:
                    # Timeout totale superato: ci arrendiamo
                    self.get_logger().error(f"❌ Target perso definitivamente (Superati {self.MAX_OCCLUSION_TIME}s totali). Ritorno all'esplorazione.")
                    self.tracker.reset()
                    self.target_state = "LOST"
                    is_target_active = False

        # --- 5. Aggiornamento Behavior Tree ---
        detected_msg = Bool()
        detected_msg.data = is_target_active
        self.detected_pub.publish(detected_msg)

        cv2.imshow("TurtleBot 4 Camera View", cv_image)
        cv2.waitKey(1)

    def _publish_global_pose(self, x, y, current_time):
        """Crea e pubblica il messaggio PoseStamped con i dati filtrati da Kalman."""
        filtered_pose = PoseStamped()
        filtered_pose.header.frame_id = 'map'
        filtered_pose.header.stamp = current_time.to_msg()
        filtered_pose.pose.position.x = x
        filtered_pose.pose.position.y = y
        filtered_pose.pose.position.z = 0.0
        filtered_pose.pose.orientation.w = 1.0 # Nessuna rotazione per ora, il BT calcola lo Yaw
        
        self.pose_pub.publish(filtered_pose)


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