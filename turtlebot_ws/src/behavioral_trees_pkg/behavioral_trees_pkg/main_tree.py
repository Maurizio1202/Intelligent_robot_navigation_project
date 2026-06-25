#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
import py_trees
import py_trees_ros.trees

from py_trees.decorators import EternalGuard
from behavioral_trees_pkg.blackboard_keys import BlackboardKeys
from behavioral_trees_pkg.trees.perception_tree import build_perception_tree
from behavioral_trees_pkg.trees.global_exploration_tree import build_global_exploration_tree
from behavioral_trees_pkg.trees.tracking_tree import build_tracking_tree
from behavioral_trees_pkg.trees.local_search_tree import build_local_search_tree

def condition_tracking(blackboard: py_trees.blackboard.Blackboard) -> bool:
    
    """
    Condizione per il ramo di inseguimento del target.
    Restituisce True se il target è stato rilevato, altrimenti False.
    """

    return blackboard.get(BlackboardKeys.TARGET_DETECTED.value) is True

def condition_local_exploration(blackboard: py_trees.blackboard.Blackboard) -> bool:

    """
    Condizione per il ramo di esplorazione locale.
    Restituisce True se il target non è stato rilevato e l'esplorazione locale è pendente, altrimenti False.
    """

    return (blackboard.get(BlackboardKeys.TARGET_DETECTED.value) is not True and
            blackboard.get(BlackboardKeys.LOCAL_EXPLORATION_PENDING.value) is True)

def condition_global_exploration(blackboard: py_trees.blackboard.Blackboard) -> bool:

    """
    Condizione per il ramo di esplorazione globale.
    Restituisce True se il target non è stato rilevato e l'esplorazione locale non è pendente, altrimenti False.
    """

    return (blackboard.get(BlackboardKeys.TARGET_DETECTED.value) is not True and
            blackboard.get(BlackboardKeys.LOCAL_EXPLORATION_PENDING.value) is not True)

def create_root() -> py_trees.behaviour.Behaviour:

    """
    Assembla l'albero comportamentale completo.

    Struttura:
    ──────────────────────────────────────────────────────────────────────────
    TurtleBot4 Behavior Tree  [Parallel, SuccessOnAll]
    │
    ├── Perception Tree       [Parallel]        ← legge sensori, aggiorna BB
    │
    └── Main Control Tree     [Selector, memory=False]
        │
        │   Tick ad ogni ciclo, in ordine di priorità:
        │
        ├── Follow Target Guard       [EternalGuard]   ALTA priorità
        │       condizione: TARGET_DETECTED == True
        │       └── Follow Target Tree [Sequence, memory=False]
        │               ├── Target Detection Node
        │               ├── Local Search Flag Node (LOCAL_EXPLORATION_PENDING = True)
        │               ├── Local Search Reset Zone Node (active_zone_name = "")
        │               ├── Local Search Reset Global Init Node (global_exploration_initialized = False)
        │               └── Follow Target Navigation Node
        │
        ├── Local Search Guard  [EternalGuard]   MEDIA priorità
        │       condizione: TARGET_DETECTED == False AND LOCAL_EXPLORATION_PENDING == True
        │       └── Local Search Tree [Sequence, memory=False]
        │               ├── Local Search Init Node
        │               ├── Local Search Navigation Node
        │               └── Local Search Get Next Node
        │
        └── Global Exploration Guard [EternalGuard] BASSA priorità
                condizione: TARGET_DETECTED == False AND LOCAL_EXPLORATION_PENDING == False
                └── Global Exploration Tree [Sequence, memory=False]
                        ├── Global Exploration Init Node
                        ├── Global Exploration Navigation Node
                        └── Global Exploration Get Next Node

    Flusso per stato:
      1. Target Visibile (Inseguimento o predizione Kalman attiva nel nodo di visione):
         - TARGET_DETECTED = True.
         - Follow Target Guard fa passare il tick → Follow Target Tree RUNNING.
         - Viene scritto sulla BB il flag LOCAL_EXPLORATION_PENDING = True e resettate le memorie delle esplorazioni.
         - Il Selector si ferma qui; gli altri rami non vengono toccati.

      2. Target Perso (scaduto il timeout del filtro di Kalman nel nodo di visione):
         - TARGET_DETECTED diventa False, ma LOCAL_EXPLORATION_PENDING è rimasto True.
         - Ramo 1 fallisce. Il Selector valuta il Ramo 2.
         - Local Search Guard fa passare il tick → Local Search Tree RUNNING.
         - Il robot inizializza e naviga il grafo della zona locale, scegliendo i bivi tramite similarità coseno con l'ultima direzione di fuga.

      3. Fine Esplorazione Locale (senza aver ritrovato il target):
         - Il nodo Local Search Get Next Node rileva che tutti i nodi della zona sono stati visitati.
         - Esegue il reset dei flag sulla BB (LOCAL_EXPLORATION_PENDING = False, active_zone_name = "", global_exploration_initialized = False) e restituisce FAILURE.
         - Al tick successivo, sia il Ramo 1 che il Ramo 2 falliscono.
         - Il Selector attiva il Ramo 3 → Global Exploration Guard passa → L'esplorazione globale riparte ricalcolando dinamicamente il nodo più vicino all'attuale posizione del robot.

      4. Rilevamento Target durante l'Esplorazione (Locale o Globale):
         - Appena TARGET_DETECTED torna True, la natura reattiva del Selector (memory=False) 
           interrompe immediatamente qualsiasi esplorazione attiva al tick successivo.
         - Il controllo torna istantaneamente al Ramo 1 di Inseguimento (che cancellerà la memoria della zona appena interrotta per ripartire da zero alla prossima perdita).
    ──────────────────────────────────────────────────────────────────────────
    """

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

    root = py_trees.composites.Parallel(
        name="TurtleBot4 Behavior Tree",
        policy=py_trees.common.ParallelPolicy.SuccessOnAll(synchronise=False),
    )

    perception_branch = build_perception_tree()

    main_control_tree = py_trees.composites.Selector(
        name="Main Control Tree",
        memory=False,
    )

    guarded_tracking = EternalGuard(
        name="Follow Target Guard",
        condition=condition_tracking,
        blackboard_keys={BlackboardKeys.TARGET_DETECTED.value},
        child=build_tracking_tree(),
    )

    guarded_local_explo = EternalGuard(
        name="Local Search Guard",
        condition=condition_local_exploration,
        blackboard_keys={BlackboardKeys.TARGET_DETECTED.value, BlackboardKeys.LOCAL_EXPLORATION_PENDING.value},
        child=build_local_search_tree(),
    )

    guarded_global_explo = EternalGuard(
        name="Global Exploration Guard",
        condition=condition_global_exploration,
        blackboard_keys={BlackboardKeys.TARGET_DETECTED.value, BlackboardKeys.LOCAL_EXPLORATION_PENDING.value},
        child=build_global_exploration_tree(),
    )

    main_control_tree.add_children([guarded_tracking, guarded_local_explo, guarded_global_explo])
    
    root.add_children([perception_branch, main_control_tree])

    return root

def main():

    """
    Funzione principale per l'esecuzione dell'albero comportamentale.
    Inizializza ROS2, crea l'albero comportamentale, lo configura e avvia il ciclo di tick.
    Gestisce anche l'interruzione da tastiera e la chiusura pulita dell'albero e di ROS2.
    """
    
    rclpy.init()

    root = create_root()
    tree = py_trees_ros.trees.BehaviourTree(root=root, unicode_tree_debug=True)

    py_trees.display.render_dot_tree(root, name="turtlebot4_behavior_tree")

    try:
        tree.setup(timeout=15.0)

        print("\n=============================================")
        print("       TurtleBot4 — Behavior Tree           ")
        print("=============================================\n")
        print(py_trees.display.unicode_tree(root))
        print("---------------------------------------------\n")

        tree.tick_tock(period_ms=100.0)   # 10 Hz
        rclpy.spin(tree.node)

    except KeyboardInterrupt:
        print("\nArresto richiesto dall'utente.")
    finally:
        tree.shutdown()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
    