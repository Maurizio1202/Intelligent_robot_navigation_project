#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import py_trees
from py_trees.composites import Sequence
from py_trees.decorators import FailureIsSuccess # <-- NUOVO IMPORT

# Importiamo i nuovi comportamenti del grafo e l'azione di navigazione esistente
from behavioral_trees_pkg.exploration.graph_manager import InitGraphExploration, GetNextGraphNode
from behavioral_trees_pkg.actions.nav2_explore import Nav2Explore
from behavioral_trees_pkg.blackboard_keys import BlackboardKeys

def build_exploration_tree() -> py_trees.behaviour.Behaviour:
    """
    Costruisce il sotto-albero dedicato all'esplorazione autonoma tramite grafo topologico.
    """
    exploration_root = Sequence(name="Esplorazione_Grafo_Root", memory=True)
    
    # 1. Nodo di Inizializzazione (Aggancio al grafo)
    init_graph = InitGraphExploration(name="Inizializza_e_Aggancia_Grafo", filepath="graph.yaml")
    
    # 2. Loop continuo di navigazione ed estrazione dei nodi
    navigation_loop = Sequence(name="Loop_Navigazione_Grafo", memory=False)
    
    # L'azione di navigazione pura
    nav_action = Nav2Explore(
        name="Naviga_a_Nodo_Corrente", 
        pose_key=BlackboardKeys.CURRENT_EXPLORATION_POSE.value
    )
    
    # --- IL DECORATORE MAGICO ---
    # Intercetta il FAILURE di nav_action e dice alla Sequenza che è andato tutto bene,
    # permettendo l'esecuzione di 'get_next_node'.
    skip_on_failure = FailureIsSuccess(
        name="Skip_su_Ostacolo_Letale",
        child=nav_action
    )
    
    # Nodo per il prossimo arco
    get_next_node = GetNextGraphNode(name="Calcola_Prossimo_Nodo")
    
    # Collegamento dei figli al loop: inseriamo il decoratore invece dell'azione diretta!
    navigation_loop.add_children([skip_on_failure, get_next_node])
    
    # Assemblaggio finale del ramo di esplorazione
    exploration_root.add_children([init_graph, navigation_loop])
    
    return exploration_root