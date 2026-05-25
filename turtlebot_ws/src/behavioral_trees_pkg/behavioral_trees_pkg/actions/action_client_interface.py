import rclpy
import py_trees
from rclpy.action import ActionClient

class ActionClientInterface(py_trees.behaviour.Behaviour):
    """
    Classe base per gestire client di azioni ROS 2 all'interno di un BT.
    Ispirata all'architettura robusta del tuo progetto precedente.
    """
    def __init__(self, name, action_type, action_name):
        super(ActionClientInterface, self).__init__(name)
        self.action_type = action_type
        self.action_name = action_name
        self._action_client = None
        self._goal_handle = None
        self._goal_future = None
        self._result_future = None
        self._status = py_trees.common.Status.INVALID

    def setup(self, **kwargs):
        """Inizializza il client dell'azione."""
        self.node = kwargs.get('node')
        self._action_client = ActionClient(self.node, self.action_type, self.action_name)
        return True

    def update(self):
        """Logica core del nodo richiamata a ogni tick."""
        if not self._goal_handle:
            self._send_goal()
            return py_trees.common.Status.RUNNING

        if not self._result_future:
            return py_trees.common.Status.RUNNING

        if self._result_future.done():
            return py_trees.common.Status.SUCCESS
        
        return py_trees.common.Status.RUNNING

    def _send_goal(self):
        """Metodo astratto da implementare nelle classi figlie."""
        raise NotImplementedError("Devi implementare _send_goal nella classe specifica!")