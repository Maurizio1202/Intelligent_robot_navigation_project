#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
import py_trees
import py_trees_ros.trees
from py_trees.decorators import EternalGuard

# 1. Importiamo le nostre chiavi sicure
from behavioral_trees_pkg.blackboard_keys import BlackboardKeys

# 2. Importiamo i costruttori dei nostri sotto-alberi
from behavioral_trees_pkg.trees.sensors_tree import build_sensors_tree
from behavioral_trees_pkg.trees.exploration_tree import build_exploration_tree
from behavioral_trees_pkg.trees.tracking_tree import build_tracking_tree

def check_not_target_detected(blackboard: py_trees.blackboard.Blackboard) -> bool:
    """
    Funzione di controllo per l'EternalGuard.
    Ritorna True se il target NON è stato rilevato.
    """
    # Recuperiamo il valore dalla blackboard usando la nostra chiave Enum
    target_status = blackboard.get(BlackboardKeys.TARGET_DETECTED.value)
    return target_status is False

def create_root() -> py_trees.behaviour.Behaviour:
    """Crea la radice assemblando i moduli con l'aggiunta di un EternalGuard."""
    
    # --- Inizializzazione della Blackboard ---
    blackboard = py_trees.blackboard.Client(name="Main_Client")
    blackboard.register_key(key=BlackboardKeys.TARGET_DETECTED.value, access=py_trees.common.Access.WRITE)
    
    # Stato iniziale: target non rilevato
    blackboard.set(BlackboardKeys.TARGET_DETECTED.value, False)

    # --- Creazione Radice (Parallela) ---
    root = py_trees.composites.Parallel(
        name="TurtleBot4_Behavior_Tree",
        policy=py_trees.common.ParallelPolicy.SuccessOnAll(synchronise=False)
    )

    # --- Acquisizione Dati (Sensori) ---
    sensors_branch = build_sensors_tree()

    # --- Logica Decisionale (Controllo) ---
    main_control_loop = py_trees.composites.Selector(name="Main_Control_Loop", memory=False)
    
    # Ramo 1: Inseguimento (Alta priorità)
    tracking_branch = build_tracking_tree()
    
    # Ramo 2: Esplorazione con Guardia (Bassa priorità)
    # L'esplorazione gira solo se il target NON è visibile.
    exploration_branch = build_exploration_tree()
    
    guarded_exploration = EternalGuard(
        name="Guardiano_Esplorazione",
        condition=check_not_target_detected,
        blackboard_keys={BlackboardKeys.TARGET_DETECTED.value},
        child=exploration_branch
    )
    
    # Assembliamo il selettore
    main_control_loop.add_children([tracking_branch, guarded_exploration])

    # --- Assemblaggio Finale ---
    root.add_children([sensors_branch, main_control_loop])

    return root

def main():
    rclpy.init()
    
    root = create_root()
    tree = py_trees_ros.trees.BehaviourTree(root=root, unicode_tree_debug=False)
    
    try:
        tree.setup(timeout=15.0)
        
        print("\n=============================================")
        print("   Behavior Tree con EternalGuard (Demo)     ")
        print("=============================================\n")
        print(py_trees.display.unicode_tree(root))
        print("---------------------------------------------\n")
        
        tree.tick_tock(period_ms=500.0)
        rclpy.spin(tree.node)
        
    except KeyboardInterrupt:
        print("\nArresto del Behavior Tree richiesto dall'utente.")
    finally:
        tree.shutdown()
        rclpy.try_shutdown()

if __name__ == '__main__':
    main()