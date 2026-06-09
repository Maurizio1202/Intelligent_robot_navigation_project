#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import math
import py_trees
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from action_msgs.msg import GoalStatus

from behavioral_trees_pkg.actions.action_client_interface import ActionClientInterface
from behavioral_trees_pkg.blackboard_keys import BlackboardKeys

# ── Parametri di following ─────────────────────────────────────────────────
FOLLOW_DISTANCE  = 0.5   # [m]  distanza di following dal target

REPLAN_THRESHOLD = 0.2   # [m]  soglia spostamento goal prima del replan
                         #       abbassata da 0.3 per stare in linea con
                         #       il nuovo FOLLOW_DISTANCE più piccolo

EMA_ALPHA        = 0.3   # filtro EMA sulla posizione del target:
                         #       0.0 = mai si aggiorna (robot fermo)
                         #       1.0 = nessun filtro (rumore massimo)
                         #       0.3 = buon compromesso reattività/stabilità
                         #       abbassa se il robot oscilla lateralmente
                         #       alza se segue troppo lento
# ──────────────────────────────────────────────────────────────────────────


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

    Novità rispetto alla versione precedente:
      • Filtro EMA sulla posizione del target per smorzare il rumore
        laterale della stima visiva ArUco → il robot non oscilla a sinistra/destra.
      • Il filtro viene resettato in terminate() per evitare che
        al restart del following parta da una posizione filtrata vecchia.
    """

    def __init__(self, name: str = "Navigando_verso_Target"):
        super().__init__(name, NavigateToPose, "/navigate_to_pose")

        self.blackboard = py_trees.blackboard.Client(name=self.name)
        self.blackboard.register_key(
            key=BlackboardKeys.TARGET_POSE.value,
            access=py_trees.common.Access.READ,
        )
        self.blackboard.register_key(
            key=BlackboardKeys.ROBOT_POSE.value,
            access=py_trees.common.Access.READ,
        )

        self._current_goal_position     = None
        self._waiting_cancel_for_replan = False
        self._pending_replan_pose       = None

        # Filtro EMA — posizione filtrata del target in frame map
        self._filtered_tx = None
        self._filtered_ty = None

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
        if follow_goal is None:
            self.logger.info(f"[{self.name}] Robot già dentro FOLLOW_DISTANCE={FOLLOW_DISTANCE}m → fermo")
            return py_trees.common.Status.RUNNING

        # — Prima volta: invia subito —
        if not self._sending and self._goal_handle is None and not self._waiting_cancel_for_replan:
            self._send_goal_with_pose(follow_goal)
            return py_trees.common.Status.RUNNING

        # — Goal in attesa di accettazione —
        if self._goal_handle is None and not self._waiting_cancel_for_replan:
            return py_trees.common.Status.RUNNING

        # — Cancellazione per replan in corso —
        if self._waiting_cancel_for_replan:
            return py_trees.common.Status.RUNNING

        # — Goal attivo: replan se necessario —
        if self._goal_handle is not None and self._current_goal_position is not None:
            shift = _euclidean_2d(follow_goal.pose.position, self._current_goal_position)
            if shift > REPLAN_THRESHOLD:
                self.logger.info(
                    f"[{self.name}] Replan: goal spostato {shift:.2f}m > {REPLAN_THRESHOLD}m"
                )
                self._waiting_cancel_for_replan = True
                self._pending_replan_pose = follow_goal
                cancel_fut = self._goal_handle.cancel_goal_async()
                cancel_fut.add_done_callback(
                    lambda f: self._replan_after_cancel(f, self._pending_replan_pose)
                )
                return py_trees.common.Status.RUNNING

        return super().update()

    # ──────────────────────────────────────────────────────────────────────
    # Calcolo goal con filtro EMA
    # ──────────────────────────────────────────────────────────────────────

    def _compute_follow_goal(self, target_pose: PoseStamped, robot_odom) -> PoseStamped | None:
        """
        1. Applica filtro EMA alla posizione grezza del target per smorzare
           il rumore laterale della stima ArUco.
        2. Calcola il punto G sulla retta robot→target a FOLLOW_DISTANCE dal target.
        3. Restituisce None se il robot è già abbastanza vicino.
        """
        tx_raw = target_pose.pose.position.x
        ty_raw = target_pose.pose.position.y
        rx     = robot_odom.pose.pose.position.x
        ry     = robot_odom.pose.pose.position.y

        # — Filtro EMA —
        if self._filtered_tx is None:
            # Prima misura: inizializza direttamente senza filtrare
            self._filtered_tx = tx_raw
            self._filtered_ty = ty_raw
            self.logger.info(f"[{self.name}] EMA inizializzato: target_raw=({tx_raw:.2f},{ty_raw:.2f})")
        else:
            self._filtered_tx = EMA_ALPHA * tx_raw + (1.0 - EMA_ALPHA) * self._filtered_tx
            self._filtered_ty = EMA_ALPHA * ty_raw + (1.0 - EMA_ALPHA) * self._filtered_ty

        tx = self._filtered_tx
        ty = self._filtered_ty

        dx   = tx - rx
        dy   = ty - ry
        dist = math.sqrt(dx ** 2 + dy ** 2)

        # — Debug: mostra raw vs filtrato e distanza —
        self.logger.info(
            f"[{self.name}] "
            f"target_raw=({tx_raw:.2f},{ty_raw:.2f}) "
            f"target_ema=({tx:.2f},{ty:.2f}) "
            f"robot=({rx:.2f},{ry:.2f}) "
            f"dist={dist:.2f}m "
            f"yaw={math.degrees(math.atan2(dy, dx)):.1f}°"
        )

        if dist <= FOLLOW_DISTANCE:
            return None

        ratio = (dist - FOLLOW_DISTANCE) / dist
        gx = rx + dx * ratio
        gy = ry + dy * ratio
        yaw = math.atan2(dy, dx)

        self.logger.info(
            f"[{self.name}] → goal=({gx:.2f},{gy:.2f}) yaw={math.degrees(yaw):.1f}°"
        )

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

        self._current_goal_position = pose.pose.position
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

    def _replan_after_cancel(self, cancel_future, new_pose: PoseStamped):
        self.logger.info(f"[{self.name}] Cancellazione OK → invio goal aggiornato")
        self._reset_state()
        self._waiting_cancel_for_replan = False
        self._send_goal_with_pose(new_pose)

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
        # Reset filtro EMA: al prossimo avvio parte dalla posizione reale
        # senza essere influenzato da misure vecchie
        self._filtered_tx               = None
        self._filtered_ty               = None
        self._waiting_cancel_for_replan = False
        self._current_goal_position     = None
        self._pending_replan_pose       = None
        self.logger.info(f"[{self.name}] terminate() → filtro EMA e stato resettati")
        super().terminate(new_status)