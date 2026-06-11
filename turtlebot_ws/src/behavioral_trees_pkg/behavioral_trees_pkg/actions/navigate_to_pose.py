#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import math
import py_trees
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from action_msgs.msg import GoalStatus
import rclpy
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

from behavioral_trees_pkg.actions.action_client_interface import ActionClientInterface
from behavioral_trees_pkg.blackboard_keys import BlackboardKeys

# ── Parametri di following ─────────────────────────────────────────────────
FOLLOW_DISTANCE  = 0.5   # [m]  distanza di following dal target

def _euclidean_2d(p1, p2) -> float:
    return math.sqrt((p1.x - p2.x) ** 2 + (p1.y - p2.y) ** 2)


def _yaw_to_quaternion(yaw: float):
    from geometry_msgs.msg import Quaternion
    q = Quaternion()
    q.z = math.sin(yaw / 2.0)
    q.w = math.cos(yaw / 2.0)
    return q


class Nav2NavigateToPose(ActionClientInterface):
    """
    Nodo di following ibrido Nav2 + controllo custom del goal.
    """

    def __init__(self, name: str = "Navigando_verso_Target"):
        super().__init__(name, NavigateToPose, "/navigate_to_pose")

        self.tf_buffer = Buffer()

        self.blackboard = py_trees.blackboard.Client(name=self.name)
        self.blackboard.register_key(
            key=BlackboardKeys.TARGET_POSE.value,
            access=py_trees.common.Access.READ,
        )
        self.blackboard.register_key(
            key=BlackboardKeys.ROBOT_POSE.value,
            access=py_trees.common.Access.READ,
        )
    
    def setup(self, **kwargs):
        """
        Inizializza i componenti ROS 2 legati al ciclo di vita del nodo
        quando il Behavior Tree è pronto e ha agganciato il nodo reale.
        """
        # 1. Chiama il setup della classe base per agganciare la variabile self.node
        super().setup(**kwargs)
        
        # 2. Recupera il nodo (può essere in self.node o passato nei kwargs)
        node = kwargs.get('node') if kwargs.get('node') is not None else self.node
        
        if node is None:
            self.logger.error(f"[{self.name}] Impossibile inizializzare TF2: nodo ROS 2 non disponibile!")
            raise RuntimeError(f"[{self.name}] Nodo ROS 2 assente nel metodo setup().")
            
        # 3. Crea il TransformListener in totale sicurezza
        self.tf_listener = TransformListener(self.tf_buffer, node)
        self.logger.info(f"[{self.name}] TF2 Listener inizializzato con successo in fase di setup.")

    # ──────────────────────────────────────────────────────────────────────
    # update
    # ──────────────────────────────────────────────────────────────────────
    def update(self) -> py_trees.common.Status:

            target_pose = self._read_bb(BlackboardKeys.TARGET_POSE.value)
            robot_odom  = self._read_bb(BlackboardKeys.ROBOT_POSE.value)

            if target_pose is None or robot_odom is None:
                self.logger.warning(f"[{self.name}] BB non pronta: "
                                    f"target={'ok' if target_pose else 'None'} "
                                    f"odom={'ok' if robot_odom else 'None'}")
                return py_trees.common.Status.RUNNING

            follow_goal = self._compute_follow_goal(target_pose, robot_odom)
            
            # Il blocco sottostante ora scatterà solo se fallisce la TF, 
            # dato che il goal viene sempre generato (traslazione o rotazione)
            if follow_goal is None:
                return py_trees.common.Status.RUNNING

            # — Prima volta: invia subito —
            if not self._sending and self._goal_handle is None:
                self._send_goal_with_pose(follow_goal)
                return py_trees.common.Status.RUNNING

            # — Goal in attesa di accettazione —
            if self._goal_handle is None:
                return py_trees.common.Status.RUNNING

            # Deleghiamo la gestione dello stato di avanzamento alla classe ActionClientInterface
            return super().update()

    # ──────────────────────────────────────────────────────────────────────
    # Calcolo goal 
    # ──────────────────────────────────────────────────────────────────────

    def _compute_follow_goal(self, target_pose: PoseStamped, robot_odom) -> PoseStamped | None:
        tx_raw = target_pose.pose.position.x
        ty_raw = target_pose.pose.position.y
        
        # --- FIX DEFINITIVO: Leggiamo rx, ry direttamente dal frame 'map' ---
        try:
            # Chiediamo al sistema TF dove si trova esattamente il centro del robot
            t = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
            rx = t.transform.translation.x
            ry = t.transform.translation.y
        except Exception as e:
            self.logger.debug(f"[{self.name}] Attesa allineamento TF map->base_link...")
            return None

        tx = tx_raw
        ty = ty_raw

        dx   = tx - rx
        dy   = ty - ry
        dist = math.sqrt(dx ** 2 + dy ** 2)
        yaw  = math.atan2(dy, dx)

        self.logger.info(
            f"[{self.name}] "
            f"target_map=({tx:.2f},{ty:.2f}) "
            f"robot_map=({rx:.2f},{ry:.2f}) "
            f"dist={dist:.2f}m "
            f"yaw={math.degrees(yaw):.1f}°"
        )

        # Se il target è entro la FOLLOW_DISTANCE, il robot imposta le proprie 
        # coordinate attuali come goal spaziale, ma usa l'orientamento verso il target.
        if dist <= FOLLOW_DISTANCE:
            gx = rx
            gy = ry
            self.logger.info(f"[{self.name}] Distanza < {FOLLOW_DISTANCE}m. Imposto goal per ROTAZIONE SUL POSTO.")
        else:
            ratio = (dist - FOLLOW_DISTANCE) / dist
            gx = rx + dx * ratio
            gy = ry + dy * ratio

        goal = PoseStamped()
        goal.header.frame_id = "map"
        goal.header.stamp    = self.node.get_clock().now().to_msg()
        goal.pose.position.x = gx
        goal.pose.position.y = gy
        goal.pose.position.z = 0.0
        goal.pose.orientation = _yaw_to_quaternion(yaw)

        return goal

    # ──────────────────────────────────────────────────────────────────────
    # Invio goal e callbacks
    # ──────────────────────────────────────────────────────────────────────

    def _send_goal_with_pose(self, pose: PoseStamped):
        goal_msg      = NavigateToPose.Goal()
        goal_msg.pose = pose

        x = pose.pose.position.x
        y = pose.pose.position.y
        self.logger.info(f"[{self.name}] ▶️  INVIO GOAL NAV2  X={x:.2f}  Y={y:.2f}")

        self._sending               = True
        self._goal_future           = self._action_client.send_goal_async(goal_msg)
        self._goal_future.add_done_callback(self._goal_response_callback)

    def _goal_response_callback(self, future):
        self._goal_handle = future.result()
        self._sending     = False

        if not self._goal_handle.accepted:
            self.logger.error(f"[{self.name}] ❌ Nav2 ha rifiutato il goal")
            self._reset_state()
            return

        self.logger.info(f"[{self.name}] ✅ Nav2 ha accettato il goal")
        self._result_future = self._goal_handle.get_result_async()
        self._result_future.add_done_callback(self._result_callback)

    def _result_callback(self, future):
        status = future.result().status if future.result() else GoalStatus.STATUS_UNKNOWN
        self.logger.info(f"[{self.name}] 🏁 Goal completato, status={status}")

    # ──────────────────────────────────────────────────────────────────────
    # Helpers
    # ──────────────────────────────────────────────────────────────────────

    def _read_bb(self, key: str):
        try:
            return self.blackboard.get(key)
        except KeyError:
            return None

    # ──────────────────────────────────────────────────────────────────────
    # terminate
    # ──────────────────────────────────────────────────────────────────────

    def terminate(self, new_status: py_trees.common.Status):
        self.logger.info(f"[{self.name}] terminate() → stato resettato")
        super().terminate(new_status)