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
        self.marker_size_meters = 0.15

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

        if ids is not None and len(ids) > 0:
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
                # Distanza in profondità e offset laterale nel frame ottico
                distance_z = (self.marker_size_meters * self.fx) / pixel_width
                offset_x   = (center_x_pixel - self.cx) * (distance_z / self.fx)

                # — Posa nel frame ottico della camera —
                # Nel frame ottico: Z = avanti, X = destra, Y = basso
                pose_optical = PoseStamped()
                pose_optical.header.stamp    = rclpy.time.Time().to_msg()  # ultima TF disponibile
                pose_optical.header.frame_id = self.camera_frame_id
                pose_optical.pose.position.x = offset_x
                pose_optical.pose.position.y = 0.0
                pose_optical.pose.position.z = distance_z
                pose_optical.pose.orientation.w = 1.0

                try:
                    # — TF2 trasforma direttamente in frame 'map' —
                    # Pubblichiamo la posizione REALE del target sulla mappa.
                    # Nessun offset di sicurezza qui: è responsabilità di Nav2NavigateToPose
                    # nel BT calcolare il punto di following a FOLLOW_DISTANCE dal target.
                    target_global = self.tf_buffer.transform(pose_optical, 'map')

                    self.get_logger().info(
                        f"optical: x={offset_x:.2f} z={distance_z:.2f} | "
                        f"map: ({target_global.pose.position.x:.2f}, {target_global.pose.position.y:.2f})"
                    )

                    target_global.pose.position.z = 0.0   # forziamo piano 2D
                    target_global.header.stamp = self.get_clock().now().to_msg()

                    self.get_logger().info(
                        f"Z_stimato={distance_z:.2f}m | "
                        f"Target_map=({target_global.pose.position.x:.2f}, "
                        f"{target_global.pose.position.y:.2f})"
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