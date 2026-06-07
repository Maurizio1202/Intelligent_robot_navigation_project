#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import py_trees
from rclpy.action import ActionClient
from action_msgs.msg import GoalStatus


class ActionClientInterface(py_trees.behaviour.Behaviour):
    """
    Classe base per gestire client di azioni ROS 2 all'interno di un BT.

    Gestione del ciclo di vita del goal:
      - _send_goal()      → da implementare nelle classi figlie
      - cancel_goal()     → cancella il goal in corso su Nav2
      - terminate()       → chiamato dal BT quando il nodo viene interrotto
                            (es. il Selector passa a un ramo di recovery):
                            cancella automaticamente il goal attivo.
    """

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
        self._sending        = False   # guard: evita goal multipli in volo

    # ------------------------------------------------------------------
    # Ciclo di vita py_trees
    # ------------------------------------------------------------------

    def setup(self, **kwargs):
        """Crea il client dell'azione; chiamato una volta all'avvio."""
        self.node = kwargs.get("node")
        if self.node is None:
            raise RuntimeError(f"[{self.name}] Nessun nodo ROS passato a setup()!")
        self._action_client = ActionClient(self.node, self.action_type, self.action_name)
        self.logger.info(f"[{self.name}] ActionClient creato per '{self.action_name}'")
        return True

    def update(self) -> py_trees.common.Status:
        """Logica core; richiamata a ogni tick del BT."""

        # — Goal non ancora inviato —
        if not self._sending and self._goal_handle is None:
            self._send_goal()
            self._sending = True
            return py_trees.common.Status.RUNNING

        # — Goal inviato, in attesa che Nav2 lo accetti —
        if self._goal_handle is None:
            return py_trees.common.Status.RUNNING

        # — Goal accettato, in attesa del risultato —
        if self._result_future is None:
            return py_trees.common.Status.RUNNING

        if not self._result_future.done():
            return py_trees.common.Status.RUNNING

        # — Risultato disponibile —
        result   = self._result_future.result()
        status   = result.status if result else GoalStatus.STATUS_UNKNOWN
        self._reset_state()
        return self._interpret_result(status)

    def terminate(self, new_status: py_trees.common.Status):
        """
        Chiamato dal BT quando il nodo viene interrotto (INVALID o FAILURE).
        Cancella il goal attivo su Nav2 per non lasciare il robot in moto.
        """
        if self._goal_handle is not None:
            self.logger.info(f"[{self.name}] Interrupt → cancello goal su Nav2")
            self.cancel_goal()

    # ------------------------------------------------------------------
    # Helpers
    # ------------------------------------------------------------------

    def cancel_goal(self):
        """Cancella il goal attivo; non bloccante."""
        if self._goal_handle is not None:
            self._cancel_future = self._goal_handle.cancel_goal_async()
            self._cancel_future.add_done_callback(self._cancel_done_callback)

    def _cancel_done_callback(self, future):
        self.logger.info(f"[{self.name}] Cancellazione goal confermata da Nav2")
        self._reset_state()

    def _reset_state(self):
        """Riporta l'interfaccia allo stato iniziale; pronta per il prossimo goal."""
        self._goal_handle   = None
        self._goal_future   = None
        self._result_future = None
        self._cancel_future = None
        self._sending       = False

    def _interpret_result(self, status: int) -> py_trees.common.Status:
        """
        Mappa lo stato ROS Action → stato py_trees.
        Sovrascrivibile nelle classi figlie per logiche custom.
        """
        if status == GoalStatus.STATUS_SUCCEEDED:
            return py_trees.common.Status.SUCCESS
        return py_trees.common.Status.FAILURE

    # ------------------------------------------------------------------
    # Astratto: da implementare nelle classi figlie
    # ------------------------------------------------------------------

    def _send_goal(self):
        raise NotImplementedError(f"[{self.name}] Implementa _send_goal()!")