#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import math
import rclpy
import py_trees
from geometry_msgs.msg import PoseStamped, Quaternion
from nav2_msgs.action import NavigateToPose
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

from behavioral_trees_pkg.actions.action_client_interface import ActionClientInterface
from behavioral_trees_pkg.blackboard_keys import BlackboardKeys

FOLLOW_DISTANCE   = 0.2   # [m]  stop quando sei già abbastanza vicino
REPLAN_INTERVAL   = 0.3   # [s]  quanto spesso mandi un nuovo goal (preempt)
MIN_DELTA         = 0.05  # [m]  sotto questa soglia di spostamento del target non rimandiamo

def _yaw_to_quaternion(yaw: float) -> Quaternion:
    q = Quaternion()
    q.z = math.sin(yaw / 2.0)
    q.w = math.cos(yaw / 2.0)
    return q


class Nav2Follow(ActionClientInterface):
    """
    Following fluido basato su goal preemption di Nav2.

    Invece di aspettare il completamento del goal corrente prima di mandarne
    uno nuovo, inviamo un goal aggiornato ogni REPLAN_INTERVAL secondi mentre
    Nav2 è ancora in movimento. Nav2 accetta il nuovo goal e sostituisce
    il precedente senza fermarsi, eliminando il classico "stop-and-go".

    Flusso:
      1. initialise() — invia il primo goal
      2. update()     — ogni REPLAN_INTERVAL secondi invia un goal aggiornato
                        via _send_new_goal() (preempt diretto, no cancel)
      3. terminate()  — cancella il goal solo se l'albero interrompe il nodo
    """

    def __init__(self, name="Naviga_Following"):
        super().__init__(name, NavigateToPose, "/navigate_to_pose")

        self.tf_buffer   = Buffer()
        self.tf_listener = None

        self.blackboard = py_trees.blackboard.Client(name=self.name)
        self.blackboard.register_key(
            key=BlackboardKeys.TARGET_POSE.value,
            access=py_trees.common.Access.READ
        )

        self._last_replan_time = None  # quando abbiamo mandato l'ultimo goal
        self._last_goal_xy     = None  # (gx, gy) dell'ultimo goal inviato

    # ------------------------------------------------------------------
    # Setup
    # ------------------------------------------------------------------

    def setup(self, **kwargs):
        super().setup(**kwargs)
        self.tf_listener = TransformListener(self.tf_buffer, self.node)
        self.logger.info(f"[{self.name}] TF2 Listener inizializzato.")
        return True

    # ------------------------------------------------------------------
    # Lifecycle
    # ------------------------------------------------------------------

    def initialise(self):
        """Chiamato quando il nodo diventa attivo: invia subito il primo goal."""
        super().initialise()
        self._last_replan_time = None
        self._last_goal_xy     = None
        self.logger.info(f"[{self.name}] 🚀 Avvio following con preemption ogni {REPLAN_INTERVAL}s.")

    def update(self) -> py_trees.common.Status:
        """
        Tick principale.

        - Se non c'è ancora un goal attivo, lasciamo che ActionClientInterface
          chiami _generate_goal_msg() e lo invii normalmente.
        - Se il goal è RUNNING e sono passati REPLAN_INTERVAL secondi, calcoliamo
          il nuovo goal e lo inviamo direttamente con _send_new_goal() senza
          cancellare quello corrente (preempt).
        """
        # Ottieni lo stato corrente dal parent (gestisce callback, result, ecc.)
        status = super().update()

        if status == py_trees.common.Status.RUNNING:
            now = self.node.get_clock().now()
            elapsed = (
                (now - self._last_replan_time).nanoseconds / 1e9
                if self._last_replan_time is not None else REPLAN_INTERVAL
            )

            if elapsed >= REPLAN_INTERVAL:
                new_goal = self._generate_goal_msg()
                if new_goal is not None and self._goal_has_moved(new_goal):
                    self._send_new_goal(new_goal)
                    self._last_replan_time = now
                    self._last_goal_xy = (
                        new_goal.pose.pose.position.x,
                        new_goal.pose.pose.position.y,
                    )

        elif status in (py_trees.common.Status.SUCCESS,
                        py_trees.common.Status.FAILURE):
            # Goal terminato da solo (es. SUCCESS quando è arrivato):
            # l'albero deciderà se mandarcelo di nuovo.
            self.logger.info(f"[{self.name}] Goal terminato con: {status.name}.")

        return status

    # ------------------------------------------------------------------
    # Goal generation
    # ------------------------------------------------------------------

    def _generate_goal_msg(self):
        """
        Calcola la posa goal: un punto a FOLLOW_DISTANCE metri dal target,
        lungo la linea robot→target, con orientamento rivolto verso il target.
        """
        try:
            target_pose = self.blackboard.get(BlackboardKeys.TARGET_POSE.value)
        except KeyError:
            target_pose = None

        if target_pose is None:
            self.logger.warning(f"[{self.name}] Target assente dalla BB.")
            return None

        tx = target_pose.pose.position.x
        ty = target_pose.pose.position.y

        try:
            t  = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
            rx = t.transform.translation.x
            ry = t.transform.translation.y
        except Exception:
            self.logger.debug(f"[{self.name}] Attesa allineamento TF map->base_link...")
            return None

        dx   = tx - rx
        dy   = ty - ry
        dist = math.sqrt(dx ** 2 + dy ** 2)
        yaw  = math.atan2(dy, dx)

        if dist <= FOLLOW_DISTANCE:
            # Già abbastanza vicino: ruota sul posto verso il target
            gx, gy = rx, ry
            self.logger.info(f"[{self.name}] Dentro FOLLOW_DISTANCE — rotazione sul posto.")
        else:
            ratio = (dist - FOLLOW_DISTANCE) / dist
            gx = rx + dx * ratio
            gy = ry + dy * ratio

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = "map"
        goal_msg.pose.header.stamp    = self.node.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = gx
        goal_msg.pose.pose.position.y = gy
        goal_msg.pose.pose.position.z = 0.0
        goal_msg.pose.pose.orientation = _yaw_to_quaternion(yaw)

        self.logger.info(
            f"[{self.name}] Goal calcolato → X={gx:.2f} Y={gy:.2f} "
            f"(dist target={dist:.2f}m)"
        )
        return goal_msg

    # ------------------------------------------------------------------
    # Helpers
    # ------------------------------------------------------------------

    def _goal_has_moved(self, new_goal) -> bool:
        """
        Restituisce True se il nuovo goal è sufficientemente diverso
        dall'ultimo inviato (evita preempt inutili quando il target è fermo).
        """
        if self._last_goal_xy is None:
            return True
        gx = new_goal.pose.pose.position.x
        gy = new_goal.pose.pose.position.y
        delta = math.sqrt(
            (gx - self._last_goal_xy[0]) ** 2 +
            (gy - self._last_goal_xy[1]) ** 2
        )
        return delta >= MIN_DELTA

    def _send_new_goal(self, goal_msg):
        """
        Invia un goal preemptivo direttamente all'action client,
        senza cancellare il goal corrente.
        Nav2 BT Navigator accetta il nuovo goal e sostituisce il precedente
        nel suo controller, permettendo la continuazione del moto.
        """
        if self._action_client is None or not self._action_client.server_is_ready():
            self.logger.warning(f"[{self.name}] Action server non disponibile per preempt.")
            return

        self.logger.debug(f"[{self.name}] ↩️  Preempt goal → "
                          f"X={goal_msg.pose.pose.position.x:.2f} "
                          f"Y={goal_msg.pose.pose.position.y:.2f}")

        # Invia senza attendere il result: Nav2 gestisce il preempt internamente
        self._action_client.send_goal_async(goal_msg)