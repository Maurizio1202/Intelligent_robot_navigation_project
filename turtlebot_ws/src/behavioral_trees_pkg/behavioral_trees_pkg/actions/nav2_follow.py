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

FOLLOW_DISTANCE = 0.2  # [m]
GOAL_TIMEOUT_SEC = 5.0 # [s]

def _yaw_to_quaternion(yaw: float) -> Quaternion:
    q = Quaternion()
    q.z = math.sin(yaw / 2.0)
    q.w = math.cos(yaw / 2.0)
    return q

class Nav2Follow(ActionClientInterface):
    """
    Azione di following: calcola dinamicamente il goal basandosi sulla TF map->base_link
    e sulle coordinate del target lette dalla Blackboard.
    La logica aggiornata ignora i nuovi goal fino al completamento/fallimento del precedente
    o fino allo scadere di un timeout prestabilito.
    """
    def __init__(self, name="Naviga_Following"):
        super().__init__(name, NavigateToPose, "/navigate_to_pose")

        self.tf_buffer = Buffer()
        self.tf_listener = None

        self.blackboard = py_trees.blackboard.Client(name=self.name)
        self.blackboard.register_key(key=BlackboardKeys.TARGET_POSE.value, access=py_trees.common.Access.READ)
        
        # Nuove variabili per la gestione del timer e blocco nuovi goal
        self.goal_timeout = GOAL_TIMEOUT_SEC
        self.last_goal_time = None

    def setup(self, **kwargs):
        super().setup(**kwargs)
        self.tf_listener = TransformListener(self.tf_buffer, self.node)
        self.logger.info(f"[{self.name}] TF2 Listener inizializzato.")
        return True

    def initialise(self):
        """Chiamato automaticamente dall'albero quando il nodo passa da inattivo a RUNNING."""
        super().initialise()
        
        # Registriamo il momento in cui il goal viene effettivamente inviato a Nav2
        if self.node is not None:
            self.last_goal_time = self.node.get_clock().now()
            self.logger.info(f"[{self.name}] 🚀 Nuovo goal ACCETTATO. Ignoro nuovi target per max {self.goal_timeout}s.")
        else:
            self.logger.warning(f"[{self.name}] Attenzione: nodo ROS non disponibile per avviare il timer.")

    def update(self):
        """Chiamato ad ogni 'tick' dell'albero quando il nodo è RUNNING."""
        # Eseguiamo il comportamento standard del client di azione
        status = super().update()

        if status == py_trees.common.Status.RUNNING:
            # Il robot è in movimento verso il goal: controlliamo il timeout
            if self.last_goal_time is not None and self.node is not None:
                current_time = self.node.get_clock().now()
                elapsed = (current_time - self.last_goal_time).nanoseconds / 1e9

                if elapsed >= self.goal_timeout:
                    self.logger.warning(f"[{self.name}] ⏱️ TIMEOUT SCADUTO ({self.goal_timeout}s). Abbandono il vecchio goal.")
                    self.logger.info(f"[{self.name}] Restituisco FAILURE per forzare il reset e leggere l'ultimo target ArUco.")
                    
                    # Ritornando FAILURE forziamo l'interruzione di questo comportamento.
                    # L'albero (Sequence memory=False) ripartirà e prenderà il nuovo goal.
                    self.last_goal_time = None
                    return py_trees.common.Status.FAILURE
                else:
                    # Feedback di debug per confermare che i nuovi goal vengono ignorati in questa fase
                    self.logger.debug(f"[{self.name}] Inseguimento in corso... ignoro aggiornamenti. (elapsed: {elapsed:.1f}s)")
        else:
            # Se lo status è SUCCESS o FAILURE, il goal è stato portato a termine o ha fallito da solo
            if self.last_goal_time is not None:
                self.logger.info(f"[{self.name}] ✅ Goal precedente terminato con stato: {status.name}. Pronto per un NUOVO goal.")
                self.last_goal_time = None

        return status

    def _generate_goal_msg(self):
        try:
            target_pose = self.blackboard.get(BlackboardKeys.TARGET_POSE.value)
        except KeyError:
            target_pose = None

        if target_pose is None:
            self.logger.warning(f"[{self.name}] Target assente dalla BB.")
            return None

        tx = target_pose.pose.position.x
        ty = target_pose.pose.position.y

        # Recupero posa robot da TF
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
            rx = t.transform.translation.x
            ry = t.transform.translation.y
        except Exception:
            self.logger.debug(f"[{self.name}] Attesa allineamento TF map->base_link...")
            return None

        # Calcolo cinematica
        dx = tx - rx
        dy = ty - ry
        dist = math.sqrt(dx ** 2 + dy ** 2)
        yaw = math.atan2(dy, dx)

        if dist <= FOLLOW_DISTANCE:
            gx, gy = rx, ry
            self.logger.info(f"[{self.name}] Distanza limite. Rotazione sul posto.")
        else:
            ratio = (dist - FOLLOW_DISTANCE) / dist
            gx = rx + dx * ratio
            gy = ry + dy * ratio

        # Pacchettizzazione Goal
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = "map"
        if self.node is not None:
            goal_msg.pose.header.stamp = self.node.get_clock().now().to_msg()
            
        goal_msg.pose.pose.position.x = gx
        goal_msg.pose.pose.position.y = gy
        goal_msg.pose.pose.position.z = 0.0
        goal_msg.pose.pose.orientation = _yaw_to_quaternion(yaw)

        self.logger.info(f"[{self.name}] Generato Goal Following -> X={gx:.2f}, Y={gy:.2f}")
        return goal_msg