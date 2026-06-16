#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import py_trees
from rclpy.action import ActionClient
from action_msgs.msg import GoalStatus

class ActionClientInterface(py_trees.behaviour.Behaviour):
    def __init__(self, name: str, action_type, action_name: str):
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
        self._goal_rejected  = False
        self._latest_feedback = None

    def setup(self, **kwargs):
        self.node = kwargs.get("node")
        if self.node is None:
            raise RuntimeError(f"[{self.name}] Nessun nodo ROS passato a setup()!")
        self._action_client = ActionClient(self.node, self.action_type, self.action_name)
        self.logger.info(f"[{self.name}] ActionClient creato per '{self.action_name}'")
        return True

    def update(self) -> py_trees.common.Status:
        if self._goal_rejected:
            self._reset_state()
            return py_trees.common.Status.FAILURE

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
        if self._goal_handle is not None and new_status != py_trees.common.Status.RUNNING:
            self.logger.info(f"[{self.name}] Interrupt → cancello goal su Nav2")
            self.cancel_goal()
        super().terminate(new_status)

    def cancel_goal(self):
        if self._goal_handle is not None:
            self._cancel_future = self._goal_handle.cancel_goal_async()
            self._cancel_future.add_done_callback(self._cancel_done_callback)

    def _dispatch_goal(self, goal_msg):
        self._sending = True
        # ---> NUOVO: Agganciamo la callback del feedback <---
        self._goal_future = self._action_client.send_goal_async(
            goal_msg,
            feedback_callback=self._feedback_callback
        )
        self._goal_future.add_done_callback(self._goal_response_callback)

    # Metodo che aggiorna la variabile ogni frazione di secondo
    def _feedback_callback(self, feedback_msg):
        self._latest_feedback = feedback_msg.feedback

    def _goal_response_callback(self, future):
        self._goal_handle = future.result()
        self._sending = False

        if not self._goal_handle.accepted:
            self.logger.error(f"[{self.name}] ❌ Nav2 ha rifiutato il goal")
            self._goal_rejected = True
            return

        self.logger.info(f"[{self.name}] ✅ Nav2 ha accettato il goal")
        self._result_future = self._goal_handle.get_result_async()

    def _cancel_done_callback(self, future):
        self.logger.info(f"[{self.name}] Cancellazione confermata")
        self._reset_state()

    def _reset_state(self):
        self._goal_handle   = None
        self._goal_future   = None
        self._result_future = None
        self._cancel_future = None
        self._sending       = False
        self._goal_rejected = False
        self._latest_feedback = None

    def _interpret_result(self, status: int) -> py_trees.common.Status:
        if status == GoalStatus.STATUS_SUCCEEDED:
            return py_trees.common.Status.SUCCESS
        return py_trees.common.Status.FAILURE

    def _generate_goal_msg(self):
        raise NotImplementedError(f"[{self.name}] Implementa _generate_goal_msg()!")