import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage, CameraInfo
from std_msgs.msg import Bool
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid
from visualization_msgs.msg import Marker
from cv_bridge import CvBridge
import cv2
import math

from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
import tf2_geometry_msgs

from behavioral_trees_pkg.vision.target_tracker import TargetTracker

class TargetDetector(Node):
    def __init__(self):
        super().__init__('target_detector')

        # --- PARAMETRI FISICI ---
        self.marker_size_meters = 0.18

        self.fx = None
        self.cx = None
        self.camera_frame_id = 'oakd_rgb_camera_optical_frame'

        # --- SOTTOSCRIZIONI E PUBBLICAZIONI ---
        self.info_sub = self.create_subscription(CameraInfo, '/oakd/rgb/preview/camera_info', self.camera_info_callback, 10)
        
        # Telecamera
        from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
        camera_qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=1)
        self.subscription = self.create_subscription(CompressedImage, '/oakd/rgb/preview/image_raw/compressed', self.image_callback, camera_qos)
        
        # Local Costmap (La mappa degli ostacoli a corto raggio)
        self.latest_costmap = None
        self.costmap_sub = self.create_subscription(OccupancyGrid, '/local_costmap/costmap', self.costmap_callback, 10)

        # Publisher per il Behavior Tree
        self.detected_pub = self.create_publisher(Bool, '/target_detected_status', 10)
        self.pose_pub     = self.create_publisher(PoseStamped, '/target_pose_global', 10)
        
        # Publisher per RViz2
        self.marker_pub = self.create_publisher(Marker, '/target_markers', 10)

        self.bridge = CvBridge()
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # --- STATO E KALMAN FILTER ---
        self.tracker = TargetTracker(process_variance=0.5, measurement_variance=0.05)
        
        self.target_state = "LOST"
        self.occlusion_start_time = None
        self.PREDICTION_DELAY = 2.0
        self.MAX_OCCLUSION_TIME = 10.0 
        
        self.last_safe_x = None
        self.last_safe_y = None

        # ArUco Init
        if hasattr(cv2.aruco, 'Dictionary_get'):
            self.aruco_dict   = cv2.aruco.Dictionary_get(cv2.aruco.DICT_4X4_50)
            self.aruco_params = cv2.aruco.DetectorParameters_create()
        else:
            self.aruco_dict   = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
            self.aruco_params = cv2.aruco.DetectorParameters()

        self.get_logger().info('Nodo Visione + Kalman + Costmap Aware avviato!')

    def camera_info_callback(self, msg):
        self.fx = msg.k[0]
        self.cx = msg.k[2]
        self.camera_frame_id = msg.header.frame_id

    def costmap_callback(self, msg):
        """Salva in memoria l'ultima costmap disponibile."""
        self.latest_costmap = msg

    def _is_pose_safe_on_costmap(self, x_map, y_map):
        """Controlla se le coordinate X,Y (nel frame 'map') cadono su un ostacolo letale."""
        if self.latest_costmap is None:
            return True # Se non abbiamo ancora la costmap, diamo fiducia

        # 1. Trasformiamo le coordinate dal frame 'map' al frame della costmap (spesso 'odom')
        pose_in_map = PoseStamped()
        pose_in_map.header.frame_id = 'map'
        pose_in_map.header.stamp = self.get_clock().now().to_msg()
        pose_in_map.pose.position.x = float(x_map)
        pose_in_map.pose.position.y = float(y_map)
        pose_in_map.pose.orientation.w = 1.0

        try:
            target_frame = self.latest_costmap.header.frame_id
            pose_in_costmap = self.tf_buffer.transform(pose_in_map, target_frame)
            cx = pose_in_costmap.pose.position.x
            cy = pose_in_costmap.pose.position.y
        except Exception:
            # Se la trasformazione fallisce, assumiamo le coordinate uguali o neghiamo
            cx, cy = x_map, y_map

        # 2. Ricaviamo gli indici della matrice della costmap
        info = self.latest_costmap.info
        origin_x = info.origin.position.x
        origin_y = info.origin.position.y
        res = info.resolution

        grid_x = int((cx - origin_x) / res)
        grid_y = int((cy - origin_y) / res)

        # Se il fantasma esce dai confini della costmap locale (troppo lontano dal robot) lo blocchiamo
        if grid_x < 0 or grid_x >= info.width or grid_y < 0 or grid_y >= info.height:
            return False 

        # 3. Leggiamo il valore di "pericolo" (0-254)
        idx = grid_y * info.width + grid_x
        cost = self.latest_costmap.data[idx]
        self.get_logger().info(f"Validazione Fantasma su Costmap -> Costo: {cost}")

        # Valori: 0=Libero, 253=Inscritto/Pericoloso, 254=Ostacolo Letale, 255=Sconosciuto
        # Se il costo è maggiore di 200, è decisamente una zona non navigabile.
        if cost == 255 or cost >= 200:
            return False

        return True

    def _publish_marker(self, x, y, marker_id, r, g, b, stamp):
        """Disegna una sfera su RViz2 per vedere cosa pensa il robot."""
        marker = Marker()
        marker.header.frame_id = "map"
        marker.header.stamp = stamp
        marker.ns = "kalman"
        marker.id = marker_id
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        marker.pose.position.x = float(x)
        marker.pose.position.y = float(y)
        marker.pose.position.z = 0.2
        marker.pose.orientation.w = 1.0
        marker.scale.x = 0.15
        marker.scale.y = 0.15
        marker.scale.z = 0.15
        marker.color.r = float(r)
        marker.color.g = float(g)
        marker.color.b = float(b)
        marker.color.a = 0.8
        self.marker_pub.publish(marker)

    def image_callback(self, msg):
        if self.fx is None: return

        try:
            cv_image = self.bridge.compressed_imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            return

        if hasattr(cv2.aruco, 'ArucoDetector'):
            detector = cv2.aruco.ArucoDetector(self.aruco_dict, self.aruco_params)
            corners, ids, _ = detector.detectMarkers(cv_image)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(cv_image, self.aruco_dict, parameters=self.aruco_params)

        current_time = self.get_clock().now()
        current_time_sec = current_time.nanoseconds / 1e9
        is_target_active = False 

        # ==========================================
        # CASO A: TARGET VISIBILE
        # ==========================================
        if ids is not None and len(ids) > 0:
            cv2.aruco.drawDetectedMarkers(cv_image, corners, ids)
            
            c = corners[0][0]
            pixel_width = float((abs(c[1][0] - c[0][0]) + abs(c[2][0] - c[3][0])) / 2.0)

            if pixel_width > 0:
                img_w = cv_image.shape[1]
                scale_factor = img_w / (self.cx * 2.0) if self.cx else 1.0
                
                distance_z = (self.marker_size_meters * (self.fx * scale_factor)) / pixel_width
                offset_x   = (float(c[:, 0].mean()) - (img_w / 2.0)) * (distance_z / (self.fx * scale_factor))

                pose_opt = PoseStamped()
                pose_opt.header.stamp = rclpy.time.Time().to_msg()
                pose_opt.header.frame_id = self.camera_frame_id
                pose_opt.pose.position.x = offset_x
                pose_opt.pose.position.z = distance_z
                pose_opt.pose.orientation.w = 1.0

                try:
                    target_global = self.tf_buffer.transform(pose_opt, 'map')
                    raw_x = target_global.pose.position.x
                    raw_y = target_global.pose.position.y
                    
                    # 1. Pubblica il Marker ROSSO (Dato Grezzo)
                    self._publish_marker(raw_x, raw_y, 0, 1.0, 0.0, 0.0, target_global.header.stamp)

                    # 2. Esegui Filtro Kalman
                    pred_x, pred_y = self.tracker.update(raw_x, raw_y, current_time_sec)
                    
                    self.last_safe_x = pred_x
                    self.last_safe_y = pred_y
                    
                    if self.target_state != "VISIBLE":
                        self.get_logger().info("🎯 Target Acquisito! Kalman in Update.")
                    
                    self.target_state = "VISIBLE"
                    self.occlusion_start_time = None
                    is_target_active = True
                    
                    # 3. Pubblica il Marker VERDE (Dato Filtrato)
                    self._publish_marker(pred_x, pred_y, 1, 0.0, 1.0, 0.0, current_time.to_msg())
                    self._publish_global_pose(pred_x, pred_y, current_time)

                except TransformException:
                    pass

        # ==========================================
        # CASO B: TARGET OCCLUSO / PERSO
        # ==========================================
        else:
            if self.target_state == "VISIBLE":
                self.target_state = "OCCLUDED"
                self.occlusion_start_time = current_time_sec
                self.get_logger().warn(f"⚠️ Target occluso! Fase di attesa statica...")

            if self.target_state == "OCCLUDED":
                elapsed = current_time_sec - self.occlusion_start_time
                
                if elapsed < self.MAX_OCCLUSION_TIME:
                    is_target_active = True 
                    
                    if elapsed <= self.PREDICTION_DELAY:
                        if self.last_safe_x is not None:
                            self._publish_global_pose(self.last_safe_x, self.last_safe_y, current_time)
                            # Sfera Gialla su punto statico
                            self._publish_marker(self.last_safe_x, self.last_safe_y, 1, 1.0, 1.0, 0.0, current_time.to_msg())
                    else:
                        pred_pos = self.tracker.predict(current_time_sec)
                        if pred_pos and self.last_safe_x is not None:
                            pred_x, pred_y = pred_pos
                            
                            # --- CONTROLLO OSTALCOLI SULLA COSTMAP ---
                            if self._is_pose_safe_on_costmap(pred_x, pred_y):
                                # Il fantasma è in zona sicura, aggiorniamo il record
                                self.last_safe_x = pred_x
                                self.last_safe_y = pred_y
                                self.get_logger().info(f"👻 Fantasma libero: X={pred_x:.2f}, Y={pred_y:.2f}")
                            else:
                                # Il fantasma sta per sbattere! Blocchiamolo all'ultima posizione sicura
                                pred_x = self.last_safe_x
                                pred_y = self.last_safe_y
                                self.get_logger().warn("🛑 Fantasma fermato dalla Costmap! (Ostacolo rilevato)")

                            # Pubblica Marker GIALLO (Predizione validata/fermata)
                            self._publish_marker(pred_x, pred_y, 1, 1.0, 1.0, 0.0, current_time.to_msg())
                            self._publish_global_pose(pred_x, pred_y, current_time)
                else:
                    self.get_logger().error("❌ Target perso definitivamente. Ritorno all'esplorazione.")
                    self.tracker.reset()
                    self.target_state = "LOST"
                    is_target_active = False

        # --- Aggiornamento Behavior Tree ---
        msg = Bool()
        msg.data = is_target_active
        self.detected_pub.publish(msg)

        cv2.imshow("TurtleBot 4 Camera View", cv_image)
        cv2.waitKey(1)

    def _publish_global_pose(self, x, y, current_time):
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = current_time.to_msg()
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.orientation.w = 1.0
        self.pose_pub.publish(pose)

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