#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.executors import MultiThreadedExecutor
import py_trees
import py_trees_ros.trees
from py_trees.decorators import EternalGuard

from behavioral_trees_pkg.blackboard_keys import BlackboardKeys
from behavioral_trees_pkg.trees.sensors_tree import build_sensors_tree
from behavioral_trees_pkg.trees.global_exploration_tree import build_global_exploration_tree
from behavioral_trees_pkg.trees.tracking_tree import build_tracking_tree
from behavioral_trees_pkg.trees.local_exploration_tree import build_local_exploration_tree

# ── Funzioni di guardia ────────────────────────────────────────────────────

def condition_tracking(blackboard: py_trees.blackboard.Blackboard) -> bool:
    return blackboard.get(BlackboardKeys.TARGET_DETECTED.value) is True

def condition_local_exploration(blackboard: py_trees.blackboard.Blackboard) -> bool:
    # Target NON visibile, MA veniamo da un inseguimento
    return (blackboard.get(BlackboardKeys.TARGET_DETECTED.value) is not True and
            blackboard.get(BlackboardKeys.LOCAL_EXPLORATION_PENDING.value) is True)

def condition_global_exploration(blackboard: py_trees.blackboard.Blackboard) -> bool:
    # Target NON visibile e NON veniamo da un inseguimento
    return (blackboard.get(BlackboardKeys.TARGET_DETECTED.value) is not True and
            blackboard.get(BlackboardKeys.LOCAL_EXPLORATION_PENDING.value) is not True)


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
        ├── Guardiano_Inseguimento       [EternalGuard]   ALTA priorità
        │       condizione: TARGET_DETECTED == True
        │       └── Inseguimento_Attivo  [Sequence, memory=False]
        │               ├── Target_Visibile?
        │               ├── Set_Flag_Mini_Esplorazione (LOCAL_EXPLORATION_PENDING = True)
        │               └── Nav2_Follow_Target
        │
        ├── Guardiano_Mini_Esplorazione  [EternalGuard]   MEDIA priorità
        │       condizione: TARGET_DETECTED == False AND LOCAL_EXPLORATION_PENDING == True
        │       └── Mini_Esplorazione_Locale [Sequence, memory=True]
        │               ├── Mockup_Esplorazione_Zonale_5s (Timer)
        │               └── Reset_Flag_Mini_Esplorazione (LOCAL_EXPLORATION_PENDING = False)
        │
        └── Guardiano_Esplorazione_Globale [EternalGuard] BASSA priorità
                condizione: TARGET_DETECTED == False AND LOCAL_EXPLORATION_PENDING == False
                └── Esplorazione_Grafo_Root [Sequence, memory=True]

    Flusso per stato:
      1. Target Visibile (Inseguimento o predizione Kalman attiva nel nodo di visione):
         - TARGET_DETECTED = True.
         - Guardiano_Inseguimento fa passare il tick → Inseguimento RUNNING.
         - Viene scritto sulla BB il flag LOCAL_EXPLORATION_PENDING = True.
         - Il Selector si ferma qui; gli altri rami non vengono toccati.

      2. Target Perso (scaduto il timeout del filtro di Kalman nel nodo di visione):
         - TARGET_DETECTED diventa False, ma LOCAL_EXPLORATION_PENDING è rimasto True.
         - Ramo 1 fallisce. Il Selector valuta il Ramo 2.
         - Guardiano_Mini_Esplorazione fa passare il tick → Mini_Esplorazione_Locale RUNNING.
         - Il robot esegue il mockup dell'esplorazione locale (attesa temporizzata).

      3. Fine Mini-Esplorazione (senza aver ritrovato il target):
         - Il timer scade (SUCCESS), la sequenza esegue il reset del flag sulla BB 
           (LOCAL_EXPLORATION_PENDING = False).
         - Al tick successivo, sia il Ramo 1 che il Ramo 2 falliscono.
         - Il Selector attiva il Ramo 3 → Guardiano_Esplorazione_Globale passa → Esplorazione riparte.

      4. Rilevamento Target durante l'Esplorazione (Locale o Globale):
         - Appena TARGET_DETECTED torna True, la natura reattiva del Selector (memory=False) 
           interrompe immediatamente qualsiasi esplorazione attiva al tick successivo.
         - Il controllo torna istantaneamente al Ramo 1 di Inseguimento.
    ──────────────────────────────────────────────────────────────────────────
    """

    # — Blackboard: inizializzazione stato —
    blackboard = py_trees.blackboard.Client(name="Main_Client")
    blackboard.register_key(
        key=BlackboardKeys.TARGET_DETECTED.value,
        access=py_trees.common.Access.WRITE,
    )
    blackboard.set(BlackboardKeys.TARGET_DETECTED.value, False)

    blackboard.register_key(
        key=BlackboardKeys.LOCAL_EXPLORATION_PENDING.value, 
        access=py_trees.common.Access.WRITE)
    blackboard.set(BlackboardKeys.LOCAL_EXPLORATION_PENDING.value, False)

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

    # Ramo 1: Inseguimento (Alta Priorità)
    guarded_tracking = EternalGuard(
        name="Guardiano_Inseguimento",
        condition=condition_tracking,
        blackboard_keys={BlackboardKeys.TARGET_DETECTED.value},
        child=build_tracking_tree(),
    )

    # Ramo 2: Mini-Esplorazione (Media Priorità)
    guarded_local_explo = EternalGuard(
        name="Guardiano_Mini_Esplorazione",
        condition=condition_local_exploration,
        blackboard_keys={BlackboardKeys.TARGET_DETECTED.value, BlackboardKeys.LOCAL_EXPLORATION_PENDING.value},
        child=build_local_exploration_tree(),
    )

    # Ramo 3: Esplorazione Globale (Bassa Priorità - Fallback)
    guarded_global_explo = EternalGuard(
        name="Guardiano_Esplorazione_Globale",
        condition=condition_global_exploration,
        blackboard_keys={BlackboardKeys.TARGET_DETECTED.value, BlackboardKeys.LOCAL_EXPLORATION_PENDING.value},
        child=build_global_exploration_tree(),
    )

    main_control_loop.add_children([guarded_tracking, guarded_local_explo, guarded_global_explo])
    # main_control_loop.add_children([guarded_tracking])
    root.add_children([sensors_branch, main_control_loop])

    return root


# ── Entry point ────────────────────────────────────────────────────────────

def main():
    rclpy.init()

    root = create_root()
    tree = py_trees_ros.trees.BehaviourTree(root=root, unicode_tree_debug=False)

    try:
        tree.setup(timeout=15.0)

        print("\n=============================================")
        print("       TurtleBot4 — Behavior Tree           ")
        print("=============================================\n")
        print(py_trees.display.unicode_tree(root))
        print("---------------------------------------------\n")

        tree.tick_tock(period_ms=100.0)   # 10 Hz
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
    