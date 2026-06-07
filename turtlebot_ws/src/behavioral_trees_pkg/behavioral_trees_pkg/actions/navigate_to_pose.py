#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import math
import py_trees
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from action_msgs.msg import GoalStatus

from behavioral_trees_pkg.actions.action_client_interface import ActionClientInterface
from behavioral_trees_pkg.blackboard_keys import BlackboardKeys

# ── Parametri di following ──────────────────────────────────────────────────
FOLLOW_DISTANCE  = 1.0   # [m]  distanza di following: il goal è posto a questa
                         #       distanza dal target, nella direzione robot→target.
                         #       Il robot non si avvicina mai di più.

REPLAN_THRESHOLD = 0.3   # [m]  soglia di spostamento del GOAL calcolato rispetto
                         #       all'ultimo goal inviato. Sotto questa soglia il
                         #       goal non viene aggiornato → Nav2 lavora tranquillo.
                         #       Sopra → cancel + reinvio. Valore consigliato:
                         #       leggermente inferiore a FOLLOW_DISTANCE / 3.
# ───────────────────────────────────────────────────────────────────────────


def _euclidean_2d(p1, p2) -> float:
    """Distanza euclidea 2-D tra due geometry_msgs/Point (o Odometry.pose.pose.position)."""
    return math.sqrt((p1.x - p2.x) ** 2 + (p1.y - p2.y) ** 2)


def _yaw_to_quaternion(yaw: float):
    """Converte un angolo yaw (rad) nel quaternione corrispondente (solo rotazione su Z)."""
    from geometry_msgs.msg import Quaternion
    q = Quaternion()
    q.z = math.sin(yaw / 2.0)
    q.w = math.cos(yaw / 2.0)
    return q


class Nav2NavigateToPose(ActionClientInterface):
    """
    Nodo di following ibrido Nav2 + controllo custom del goal.

    Strategia:
    ──────────────────────────────────────────────────────────────────────────
    Invece di mandare come goal la posizione esatta del target (che causa
    goal irraggiungibili vicino a ostacoli e micro-stop continui), si calcola
    un punto di following:

        goal = robot + (target - robot) * (dist - FOLLOW_DISTANCE) / dist

    ovvero il punto sulla retta robot→target che si trova a FOLLOW_DISTANCE
    dal target (o coincide col robot se già troppo vicino).

    Il goal viene aggiornato solo quando si sposta di più di REPLAN_THRESHOLD
    rispetto all'ultimo goal inviato → Nav2 ha il tempo di completare la
    manovra di aggiramento degli ostacoli senza essere interrotto
    continuamente.

    Nav2 rimane responsabile di:
      • obstacle avoidance locale (DWB / MPPI costmap layer)
      • smoothing della traiettoria
    ──────────────────────────────────────────────────────────────────────────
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
        self.blackboard.register_key(
            key=BlackboardKeys.LAST_KNOWN_HEADING.value,
            access=py_trees.common.Access.WRITE,
        )

        self._current_goal_position  = None   # ultimo goal inviato a Nav2
        self._waiting_cancel_for_replan = False
        self._pending_replan_pose    = None

    # ──────────────────────────────────────────────────────────────────────
    # update — override con logica di replan
    # ──────────────────────────────────────────────────────────────────────

    def update(self) -> py_trees.common.Status:

        # — Leggi i dati dalla blackboard —
        target_pose = self._read_bb(BlackboardKeys.TARGET_POSE.value)
        robot_odom  = self._read_bb(BlackboardKeys.ROBOT_POSE.value)

        if target_pose is None or robot_odom is None:
            # Dati non ancora disponibili: aspetta il prossimo tick
            return py_trees.common.Status.RUNNING

        # — Calcola il goal con offset —
        follow_goal = self._compute_follow_goal(target_pose, robot_odom)
        if follow_goal is None:
            # Robot già dentro la distanza di following: fermo, aspetta
            return py_trees.common.Status.RUNNING

        # — Salva heading del target per eventuale recovery —
        self._save_last_heading(target_pose)

        # — Prima volta: invia subito —
        if not self._sending and self._goal_handle is None and not self._waiting_cancel_for_replan:
            self._send_goal_with_pose(follow_goal)
            return py_trees.common.Status.RUNNING

        # — Goal in attesa di accettazione —
        if self._goal_handle is None and not self._waiting_cancel_for_replan:
            return py_trees.common.Status.RUNNING

        # — Cancellazione per replan in corso: aspetta il callback —
        if self._waiting_cancel_for_replan:
            return py_trees.common.Status.RUNNING

        # — Goal attivo: verifica se il goal calcolato si è spostato abbastanza —
        if self._goal_handle is not None and self._current_goal_position is not None:
            shift = _euclidean_2d(follow_goal.pose.position, self._current_goal_position)
            if shift > REPLAN_THRESHOLD:
                self.logger.info(
                    f"[{self.name}] Goal spostato di {shift:.2f}m > {REPLAN_THRESHOLD}m → replan"
                )
                self._waiting_cancel_for_replan = True
                self._pending_replan_pose = follow_goal
                cancel_fut = self._goal_handle.cancel_goal_async()
                cancel_fut.add_done_callback(
                    lambda f: self._replan_after_cancel(f, self._pending_replan_pose)
                )
                return py_trees.common.Status.RUNNING

        # — Delega alla classe base: gestione result_future —
        return super().update()

    # ──────────────────────────────────────────────────────────────────────
    # Calcolo del goal con offset
    # ──────────────────────────────────────────────────────────────────────

    def _compute_follow_goal(self, target_pose: PoseStamped, robot_odom) -> PoseStamped | None:
        """
        Restituisce un PoseStamped posizionato a FOLLOW_DISTANCE dal target
        lungo la retta che connette robot e target.

        Ritorna None se il robot è già dentro FOLLOW_DISTANCE (non serve muoversi).

        Schema:
            R ──────────────── G ──── T
                               ↑
                        goal (a FOLLOW_DISTANCE da T)

        dove G = R + (T - R) * (d - FOLLOW_DISTANCE) / d
        """
        tx = target_pose.pose.position.x
        ty = target_pose.pose.position.y
        rx = robot_odom.pose.pose.position.x
        ry = robot_odom.pose.pose.position.y

        dx   = tx - rx
        dy   = ty - ry
        dist = math.sqrt(dx ** 2 + dy ** 2)

        if dist <= FOLLOW_DISTANCE:
            # Già abbastanza vicino: non muovere
            return None

        # Punto a FOLLOW_DISTANCE dal target verso il robot
        ratio = (dist - FOLLOW_DISTANCE) / dist
        gx = rx + dx * ratio
        gy = ry + dy * ratio

        # Orientamento: il robot guarda verso il target
        yaw = math.atan2(dy, dx)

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
        """Invia il goal a Nav2 e registra la posizione corrente."""
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = pose

        x = pose.pose.position.x
        y = pose.pose.position.y
        self.logger.info(f"[{self.name}] → GOAL NAV2  X={x:.2f}  Y={y:.2f}")

        self._current_goal_position = pose.pose.position
        self._sending    = True
        self._goal_future = self._action_client.send_goal_async(goal_msg)
        self._goal_future.add_done_callback(self._goal_response_callback)

    def _goal_response_callback(self, future):
        self._goal_handle = future.result()
        self._sending = False

        if not self._goal_handle.accepted:
            self.logger.error(f"[{self.name}] ❌ Nav2 ha rifiutato il goal")
            self._reset_state()
            return

        self.logger.info(f"[{self.name}] ✅ Nav2 ha accettato il goal")
        self._result_future = self._goal_handle.get_result_async()
        self._result_future.add_done_callback(self._result_callback)

    def _result_callback(self, future):
        status = future.result().status if future.result() else GoalStatus.STATUS_UNKNOWN
        self.logger.info(f"[{self.name}] 🏁 Goal raggiunto, status={status}")
        # Non reset completo: il BT gestisce il tick successivo

    def _replan_after_cancel(self, cancel_future, new_pose: PoseStamped):
        """Callback post-cancellazione: invia subito il goal aggiornato."""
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

    def _save_last_heading(self, target_pose: PoseStamped):
        try:
            self.blackboard.set(
                BlackboardKeys.LAST_KNOWN_HEADING.value,
                target_pose.pose.orientation,
            )
        except Exception:
            pass

    # ──────────────────────────────────────────────────────────────────────
    # terminate — pulizia extra rispetto alla classe base
    # ──────────────────────────────────────────────────────────────────────

    def terminate(self, new_status: py_trees.common.Status):
        self._waiting_cancel_for_replan = False
        self._current_goal_position     = None
        self._pending_replan_pose       = None
        super().terminate(new_status)   # cancella il goal su Nav2