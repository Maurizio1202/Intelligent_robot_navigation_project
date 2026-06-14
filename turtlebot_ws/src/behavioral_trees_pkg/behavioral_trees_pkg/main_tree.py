#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.executors import MultiThreadedExecutor
import py_trees
import py_trees_ros.trees
from py_trees.decorators import EternalGuard

from behavioral_trees_pkg.blackboard_keys import BlackboardKeys
from behavioral_trees_pkg.trees.sensors_tree import build_sensors_tree
from behavioral_trees_pkg.trees.exploration_tree import build_exploration_tree
from behavioral_trees_pkg.trees.tracking_tree import build_tracking_tree


# ── Funzioni di guardia ────────────────────────────────────────────────────

def target_is_detected(blackboard: py_trees.blackboard.Blackboard) -> bool:
    """Lascia passare il tick solo se il target è visibile."""
    print(f"DEBUG: target_is_detected → {blackboard.get(BlackboardKeys.TARGET_DETECTED.value)}")
    return blackboard.get(BlackboardKeys.TARGET_DETECTED.value) is True


def target_is_not_detected(blackboard: py_trees.blackboard.Blackboard) -> bool:
    """Lascia passare il tick solo se il target NON è visibile."""
    return blackboard.get(BlackboardKeys.TARGET_DETECTED.value) is not True


# ── Costruzione albero ─────────────────────────────────────────────────────

def create_root() -> py_trees.behaviour.Behaviour:
    """
    Assembla l'albero comportamentale completo.

    Struttura:
    ──────────────────────────────────────────────────────────────────────────
    TurtleBot4_Behavior_Tree  [Parallel, SuccessOnAll]
    │
    ├── Sensori_In_Ascolto    [Parallel]        ← legge sensori, aggiorna BB
    │
    └── Main_Control_Loop     [Selector, memory=False]
        │
        │   Tick ad ogni ciclo, in ordine di priorità:
        │
        ├── Guardiano_Inseguimento  [EternalGuard]   ALTA priorità
        │       condizione: TARGET_DETECTED == True
        │       └── Inseguimento_Attivo [Sequence]
        │               ├── Target_Visibile?         (ridondante ma esplicito)
        │               └── Nav2NavigateToPose        (goal con offset + replan)
        │
        └── Guardiano_Esplorazione  [EternalGuard]   BASSA priorità
                condizione: TARGET_DETECTED != True
                └── exploration_branch               (mockup → Kalman in seguito)

    Flusso per stato:
      TARGET_DETECTED = False → Guardiano_Inseguimento blocca → FAILURE
                                Selector tenta Guardiano_Esplorazione → passa → RUNNING
      TARGET_DETECTED = True  → Guardiano_Inseguimento passa → Inseguimento RUNNING
                                Selector si ferma qui, Esplorazione non viene toccata
      Occlusione (True→False) → Guardiano_Inseguimento blocca, terminate() su Nav2
                                robot fermo un tick, poi Esplorazione riparte
    ──────────────────────────────────────────────────────────────────────────

    Estensione futura (filtro di Kalman):
        Aggiungere un terzo ramo tra i due esistenti:

        Main_Control_Loop
            ├── Guardiano_Inseguimento       (TARGET_DETECTED = True)
            ├── Guardiano_Kalman_Prediction  (TARGET_DETECTED = False AND kalman_active)
            │   └── KalmanFollowBehaviour
            └── Guardiano_Esplorazione       (fallback finale)
    """

    # — Blackboard: inizializzazione stato —
    blackboard = py_trees.blackboard.Client(name="Main_Client")
    blackboard.register_key(
        key=BlackboardKeys.TARGET_DETECTED.value,
        access=py_trees.common.Access.WRITE,
    )
    blackboard.set(BlackboardKeys.TARGET_DETECTED.value, False)

    # — Root parallela: sensori + logica girano sempre insieme —
    root = py_trees.composites.Parallel(
        name="TurtleBot4_Behavior_Tree",
        policy=py_trees.common.ParallelPolicy.SuccessOnAll(synchronise=False),
    )

    # — Ramo sensori —
    sensors_branch = build_sensors_tree()

    # — Main control loop —
    main_control_loop = py_trees.composites.Selector(
        name="Main_Control_Loop",
        memory=False,   # CRITICO: ritenta sempre dal ramo 1 ad ogni tick
    )

    # Ramo 1: Inseguimento (alta priorità)
    # Il guardiano blocca immediatamente se TARGET_DETECTED è False,
    # restituendo FAILURE senza nemmeno togliere il tick alla Sequence interna.
    guarded_tracking = EternalGuard(
        name="Guardiano_Inseguimento",
        condition=target_is_detected,
        blackboard_keys={BlackboardKeys.TARGET_DETECTED.value},
        child=build_tracking_tree(),
    )

    # Ramo 2: Esplorazione (bassa priorità, fallback)
    # Raggiunto solo quando il guardiano sopra blocca (target non visibile).
    # guarded_exploration = EternalGuard(
    #     name="Guardiano_Esplorazione",
    #     condition=target_is_not_detected,
    #     blackboard_keys={BlackboardKeys.TARGET_DETECTED.value},
    #     child=build_exploration_tree(),
    # )

    # main_control_loop.add_children([guarded_tracking, guarded_exploration])
    main_control_loop.add_children([guarded_tracking])
    root.add_children([sensors_branch, main_control_loop])

    return root


# ── Entry point ────────────────────────────────────────────────────────────

def main():
    rclpy.init()

    root = create_root()
    tree = py_trees_ros.trees.BehaviourTree(root=root, unicode_tree_debug=True)

    try:
        tree.setup(timeout=15.0)

        print("\n=============================================")
        print("       TurtleBot4 — Behavior Tree           ")
        print("=============================================\n")
        print(py_trees.display.unicode_tree(root))
        print("---------------------------------------------\n")

        tree.tick_tock(period_ms=200.0)   # 5 Hz: più reattivo ai cambi di stato
        rclpy.spin(tree.node)

        # executor = MultiThreadedExecutor()
        # executor.add_node(tree.node)
        # executor.spin()

    except KeyboardInterrupt:
        print("\nArresto richiesto dall'utente.")
    finally:
        tree.shutdown()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
    