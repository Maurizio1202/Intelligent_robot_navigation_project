#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import py_trees

from rclpy.action import ActionClient
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from behavioral_trees_pkg.blackboard_keys import BlackboardKeys

class ActionClientInterface(py_trees.behaviour.Behaviour):

    """
    Interfaccia per l'invio di goal a un ActionServer ROS2.
    """

    def __init__(self, name: str, action_type, action_name: str):

        """
        Inizializza l'interfaccia per l'invio di goal a un ActionServer ROS2.
        """

        super().__init__(name)
        self.action_type   = action_type
        self.action_name   = action_name
        self.node          = None
        self._action_client  = None
        self._goal_handle    = None
        self._goal_future    = None
        self._result_future  = None
        self._cancel_future  = None
        self._sending        = False

    def setup(self, **kwargs):

        """
        Configura l'interfaccia per l'invio di goal a un ActionServer ROS2.
        """

        self.node = kwargs.get("node")
        if self.node is None:
            raise RuntimeError(f"[{self.name}] Nessun nodo ROS passato a setup()!")
        self._action_client = ActionClient(self.node, self.action_type, self.action_name)
        self.logger.info(f"[{self.name}] ActionClient creato per '{self.action_name}'")
        return True

    def update(self) -> py_trees.common.Status:

        """
        Aggiorna lo stato dell'interfaccia per l'invio di goal a un ActionServer ROS2.
        """

        if not self._sending and self._goal_handle is None:
            goal_msg = self._generate_goal_msg()
            
            if goal_msg is None:
                return py_trees.common.Status.RUNNING
                
            self._dispatch_goal(goal_msg)
            return py_trees.common.Status.RUNNING

        if self._goal_handle is None:
            return py_trees.common.Status.RUNNING

        if self._result_future is None or not self._result_future.done():
            return py_trees.common.Status.RUNNING

        result = self._result_future.result()
        status = result.status if result else GoalStatus.STATUS_UNKNOWN
        self.logger.info(f"[{self.name}] 🏁 Goal completato, status={status}")
        self._reset_state()
        return self._interpret_result(status)

    def terminate(self, new_status: py_trees.common.Status):

        """
        Termina l'interfaccia per l'invio di goal a un ActionServer ROS2.
        """

        if self._goal_handle is not None and new_status != py_trees.common.Status.RUNNING:
            self.logger.info(f"[{self.name}] Interrupt → cancello goal su Nav2")
            self.cancel_goal()
        super().terminate(new_status)

    def cancel_goal(self):

        """
        Cancella il goal inviato all'ActionServer ROS2.
        """

        if self._goal_handle is not None:
            self._cancel_future = self._goal_handle.cancel_goal_async()
            self._cancel_future.add_done_callback(self._cancel_done_callback)

    def _dispatch_goal(self, goal_msg):

        """
        Invia il goal all'ActionServer ROS2.
        """

        self._sending = True
        self._goal_future = self._action_client.send_goal_async(goal_msg)
        self._goal_future.add_done_callback(self._goal_response_callback)

    def _goal_response_callback(self, future):

        """
        Callback per la risposta al goal inviato.
        """

        self._goal_handle = future.result()
        self._sending = False

        if not self._goal_handle.accepted:
            self.logger.error(f"[{self.name}] ❌ Nav2 ha rifiutato il goal")
            self._reset_state()
            return

        self.logger.info(f"[{self.name}] ✅ Nav2 ha accettato il goal")
        self._result_future = self._goal_handle.get_result_async()

    def _cancel_done_callback(self, future):

        """
        Callback per la conferma di cancellazione del goal.
        """

        self.logger.info(f"[{self.name}] Cancellazione confermata")
        self._reset_state()

    def _reset_state(self):

        """
        Resetta lo stato dell'interfaccia per l'invio di goal a un ActionServer ROS2.
        """

        self._goal_handle   = None
        self._goal_future   = None
        self._result_future = None
        self._cancel_future = None
        self._sending       = False

    def _interpret_result(self, status: int) -> py_trees.common.Status:

        """
        Interpreta lo stato del risultato del goal inviato all'ActionServer ROS2.
        """

        if status == GoalStatus.STATUS_SUCCEEDED:
            return py_trees.common.Status.SUCCESS
        return py_trees.common.Status.FAILURE

    def _generate_goal_msg(self):

        """
        Genera il messaggio del goal da inviare all'ActionServer ROS2.
        """

        raise NotImplementedError(f"[{self.name}] Implementa _generate_goal_msg()!")
    
    def _is_target_safe_on_costmap(self, target_pose: PoseStamped) -> bool:

        """
        Controlla se il target è sicuro sulla costmap globale.
        """
        
        costmap_key = BlackboardKeys.GLOBAL_COSTMAP.value
        
        if not self.blackboard.exists(costmap_key):
            return True
            
        costmap = self.blackboard.get(costmap_key)
        if costmap is None:
            return True

        try:
            target_pose_copy = PoseStamped()
            target_pose_copy.header.frame_id = target_pose.header.frame_id
            target_pose_copy.pose = target_pose.pose
            
            if self.node is not None:
                target_pose_copy.header.stamp = self.node.get_clock().now().to_msg()

            target_frame = costmap.header.frame_id
            pose_in_costmap = self.tf_buffer.transform(target_pose_copy, target_frame)
            cx = pose_in_costmap.pose.position.x
            cy = pose_in_costmap.pose.position.y
        except Exception:
            return True 

        info = costmap.info
        origin_x = info.origin.position.x
        origin_y = info.origin.position.y
        res = info.resolution

        grid_x = int((cx - origin_x) / res)
        grid_y = int((cy - origin_y) / res)

        if grid_x < 0 or grid_x >= info.width or grid_y < 0 or grid_y >= info.height:
            return True

        idx = grid_y * info.width + grid_x
        cost = costmap.data[idx]
        
        if cost == -1 or cost >= 90:
            return False

        return True