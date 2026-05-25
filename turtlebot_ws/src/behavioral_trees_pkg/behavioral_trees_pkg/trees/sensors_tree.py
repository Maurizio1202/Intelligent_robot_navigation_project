#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import py_trees
import py_trees_ros.subscribers
import py_trees_ros.utilities
import std_msgs.msg

# Importiamo le nostre chiavi sicure
from behavioral_trees_pkg.blackboard_keys import BlackboardKeys

def build_sensors_tree() -> py_trees.behaviour.Behaviour:
    """
    Costruisce il sotto-albero dedicato all'acquisizione dati.
    Raccoglie i dati dai topic ROS 2 e li scrive sulla Blackboard.
    """
    
    # Usiamo un nodo Parallelo: vogliamo ascoltare tutti i sensori contemporaneamente,
    # senza che l'ascolto di uno blocchi l'ascolto di un altro.
    sensors_root = py_trees.composites.Parallel(
        name="Sensori_In_Ascolto",
        policy=py_trees.common.ParallelPolicy.SuccessOnAll(synchronise=False)
    )
    
    # 1. Sensore: Visione (Per ora Mockup)
    # Legge un Bool dal topic /mock_vision e lo scrive nella chiave TARGET_DETECTED
    vision_sync = py_trees_ros.subscribers.ToBlackboard(
        name="Sync_Visione_Blackboard",
        topic_name="/mock_vision",
        topic_type=std_msgs.msg.Bool,
        qos_profile=py_trees_ros.utilities.qos_profile_unlatched(),
        # Mappiamo il campo 'data' del messaggio std_msgs/Bool alla nostra variabile
        blackboard_variables={BlackboardKeys.TARGET_DETECTED.value: "data"}
    )
    
    # -------------------------------------------------------------------------
    # TODO FUTURO: Qui potrai aggiungere altri subscriber, come la stima del 
    # Filtro di Kalman, la posa del robot (AMCL), o lo stato della batteria.
    # -------------------------------------------------------------------------
    
    # Aggiungiamo i sensori al nodo parallelo radice
    sensors_root.add_child(vision_sync)
    
    return sensors_root