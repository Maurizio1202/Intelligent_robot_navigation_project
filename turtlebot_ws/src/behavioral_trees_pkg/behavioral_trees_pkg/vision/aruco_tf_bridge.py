import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage, CameraInfo
from std_msgs.msg import Bool
from geometry_msgs.msg import PoseStamped
from cv_bridge import CvBridge
import cv2
import math

from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
import tf2_geometry_msgs  # Cruciale: registra i tipi di TF2 per PoseStamped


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

        self.target_lost_tolerance = 1.0
        self.last_seen_time = self.get_clock().now()
        # TF2
        self.tf_buffer   = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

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
        self.get_logger().info(f"Camera frame: {self.camera_frame_id} | fx={self.fx:.1f} cx={self.cx:.1f}")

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

        detected_msg = Bool()
        current_time = self.get_clock().now()

        if ids is not None and len(ids) > 0:
            # 1. Aggiorniamo il timer dell'ultimo avvistamento
            self.last_seen_time = current_time
            
            if not self.is_target_visible:
                self.get_logger().info("🎯 Target Rilevato!")
                self.is_target_visible = True

            detected_msg.data = True
            cv2.aruco.drawDetectedMarkers(cv_image, corners, ids)

            # — Da pixel a metri nel frame ottico della telecamera —
            c = corners[0][0]
            center_x_pixel = float(c[:, 0].mean())

            # Larghezza robusta: media dei due lati orizzontali del marker
            width_top    = abs(c[1][0] - c[0][0])
            width_bottom = abs(c[2][0] - c[3][0])
            pixel_width  = float((width_top + width_bottom) / 2.0)

            if pixel_width > 0:
                # 1. Trova la vera larghezza dell'immagine che ti sta arrivando
                img_w = cv_image.shape[1]
                
                # 2. Forza il centro ottico (cx) al vero centro dell'immagine
                real_cx = img_w / 2.0
                
                # 3. Scala fx se la CameraInfo è sfasata rispetto all'immagine
                scale_factor = img_w / (self.cx * 2.0) if self.cx and self.cx > 0 else 1.0
                real_fx = self.fx * scale_factor

                # 4. Calcola con i valori corretti
                distance_z = (self.marker_size_meters * real_fx) / pixel_width
                offset_x   = (center_x_pixel - real_cx) * (distance_z / real_fx)

                # — Posa nel frame ottico della camera —
                pose_optical = PoseStamped()
                pose_optical.header.stamp    = msg.header.stamp  # DEVE essere msg.header.stamp
                pose_optical.header.frame_id = self.camera_frame_id
                pose_optical.pose.position.x = offset_x
                pose_optical.pose.position.y = 0.0
                pose_optical.pose.position.z = distance_z
                pose_optical.pose.orientation.w = 1.0

                try:
                    # Trasformazione in map
                    target_global = self.tf_buffer.transform(pose_optical, 'map')
                    
                    # ==============================================================
                    # CALCOLO E STAMPA DELLA DISTANZA REALE
                    # ==============================================================
                    # 1. Trova le coordinate del robot (base_link) rispetto a map
                    t_robot = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
                    rx = t_robot.transform.translation.x
                    ry = t_robot.transform.translation.y
                    
                    # 2. Estrai le coordinate del target
                    tx = target_global.pose.position.x
                    ty = target_global.pose.position.y
                    
                    # 3. Calcola la distanza euclidea 2D
                    distanza = math.sqrt((tx - rx)**2 + (ty - ry)**2)
                    
                    # 4. Stampa a schermo
                    self.get_logger().info(f"📏 Distanza Robot -> Target: {distanza:.2f} metri")
                    # ==============================================================
                    
                    # Usa il timestamp attuale SOLO per la pubblicazione finale
                    target_global.pose.position.z = 0.0
                    target_global.header.stamp = self.get_clock().now().to_msg()
                    
                    self.pose_pub.publish(target_global)

                except TransformException as ex:
                    self.get_logger().warning(f"TF Error: {ex}")
        else:
            time_since_last = (current_time - self.last_seen_time).nanoseconds / 1e9

            if time_since_last <= self.target_lost_tolerance:
                detected_msg.data = True
            else:
                if self.is_target_visible:
                    self.get_logger().warn(f"⚠️ Target Perso! (Superata tolleranza di {self.target_lost_tolerance}s)")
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