import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor

from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from std_msgs.msg import Bool
from nav2_msgs.action import NavigateToPose
import math

class AutonomousHunter(Node):
    def __init__(self):
        super().__init__('autonomous_hunter')
        
        # 1. Action Client per comandare Nav2
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        
        # 2. Subscriber per la localizzazione (sapere dove siamo sulla mappa)
        self.pose_sub = self.create_subscription(
            PoseWithCovarianceStamped, '/amcl_pose', self.pose_callback, 10)
        
        #self.pose_sub = self.create_subscription(
        #    PoseWithCovarianceStamped, '/initialpose', self.pose_callback, 10)
        # 3. Subscriber per la rilevazione dell'ArUco Marker
        self.target_sub = self.create_subscription(
            Bool, 'target_detected', self.target_callback, 10)
            
        # Stato del robot
        self.target_found = False
        self.exploration_started = False
        self.current_x = None
        self.current_y = None
        self.current_goal_handle = None
        
        # Set di Waypoint strategici (Incroci della mappa)
        self.unvisited_waypoints = [
            {'id': 1, 'x': -10.2, 'y': 5.5, 'w': 1.0},
            {'id': 2, 'x': -2.0,  'y': 5.5, 'w': 1.0},
            {'id': 3, 'x': 5.0,   'y': 5.5, 'w': 1.0},
            {'id': 4, 'x': 20.0,  'y': -5.0, 'w': 1.0}
            # Aggiungete qui gli altri waypoint ricavati da RViz
        ]

        # Timer per attendere la localizzazione iniziale senza bloccare il thread
        self.startup_timer = self.create_timer(0.5, self.check_ready_and_start)
        self.get_logger().info("Nodo avviato. In attesa di amcl_pose...")

    def pose_callback(self, msg):
        """Aggiorna costantemente la posizione stimata del robot."""
        self.current_x = msg.pose.pose.position.x
        self.current_y = msg.pose.pose.position.y

    def check_ready_and_start(self):
        """Controlla se il robot si è localizzato. Se sì, fa partire l'esplorazione."""
        if self.current_x is not None and not self.exploration_started:
            self.exploration_started = True
            self.startup_timer.cancel() # Fermiamo il timer, serve solo all'avvio
            self.get_logger().info("Posizione acquisita! Avvio Esplorazione Greedy.")
            self.send_next_best_waypoint()

    def target_callback(self, msg):
        """Si attiva ogni volta che la telecamera pubblica sul topic 'target_detected'."""
        # Se il marker è rilevato e non l'avevamo ancora trovato...
        if msg.data == True and not self.target_found:
            self.get_logger().info("🚨 BINGO! TARGET RILEVATO! 🚨")
            self.target_found = True
            
            # Annulliamo immediatamente il viaggio verso il waypoint corrente
            if self.current_goal_handle is not None:
                self.get_logger().info("Annullamento della navigazione in corso...")
                self.current_goal_handle.cancel_goal_async()
            
            # Attiviamo la logica di inseguimento (Fase 3)
            self.trigger_tracking_mode()

    def get_nearest_waypoint(self):
        """Algoritmo Greedy: Calcola e restituisce il waypoint non visitato più vicino."""
        if not self.unvisited_waypoints:
            return None
            
        best_wp = None
        min_dist = float('inf')
        
        for wp in self.unvisited_waypoints:
            dist = math.hypot(wp['x'] - self.current_x, wp['y'] - self.current_y)
            if dist < min_dist:
                min_dist = dist
                best_wp = wp
                
        return best_wp

    def send_next_best_waypoint(self):
        """Invia il prossimo waypoint ottimale a Nav2."""
        if self.target_found:
            return # Se abbiamo trovato il target, non inviamo più waypoint
            
        next_wp = self.get_nearest_waypoint()
        
        if next_wp is None:
            self.get_logger().warn("Tutti i waypoint esplorati ma target NON trovato!")
            return

        self.get_logger().info(f"🧭 Prossima destinazione ottimale: WP {next_wp['id']}")
        
        # Rimuoviamo il waypoint dalla lista
        self.unvisited_waypoints.remove(next_wp)
        
        # Costruiamo il messaggio Goal per Nav2
        goal_pose = PoseStamped()
        goal_pose.header.frame_id = 'map'
        goal_pose.header.stamp = self.get_clock().now().to_msg()
        goal_pose.pose.position.x = next_wp['x']
        goal_pose.pose.position.y = next_wp['y']
        goal_pose.pose.orientation.w = next_wp['w']
        
        # Attendiamo che Nav2 sia pronto e inviamo
        self.nav_client.wait_for_server()
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = goal_pose
        
        self.send_goal_future = self.nav_client.send_goal_async(goal_msg)
        self.send_goal_future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        """Verifica se Nav2 ha accettato il nostro waypoint."""
        self.current_goal_handle = future.result()
        if not self.current_goal_handle.accepted:
            self.get_logger().error('Nav2 ha rifiutato il Goal! Ostacolo insormontabile?')
            # Se lo rifiuta, proviamo con il prossimo
            self.send_next_best_waypoint()
            return

        self.get_logger().info('Goal accettato. Robot in movimento...')
        self.result_future = self.current_goal_handle.get_result_async()
        self.result_future.add_done_callback(self.get_result_callback)

    def get_result_callback(self, future):
        """Si attiva quando il robot raggiunge fisicamente il waypoint."""
        if not self.target_found:
            self.get_logger().info("✅ Waypoint raggiunto. Scansione area... passo al prossimo.")
            self.send_next_best_waypoint()

    def trigger_tracking_mode(self):
        """Disattiva l'esplorazione e passa la gestione al controller PID."""
        self.get_logger().info(">>> TRANSIZIONE ALLA FASE 3: INSEGUIMENTO <<<")
        # Qui potresti attivare un Timer che esegue il PID di inseguimento,
        # oppure abilitare un altro modulo software dedicato a inviare i cmd_vel.


def main(args=None):
    rclpy.init(args=args)
    
    # Usiamo il MultiThreadedExecutor per non bloccare i callback di Nav2 e della Telecamera
    executor = MultiThreadedExecutor()
    node = AutonomousHunter()
    executor.add_node(node)
    
    try:
        executor.spin()
    except KeyboardInterrupt:
        node.get_logger().info("Chiusura nodo richiesta dall'utente.")
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
