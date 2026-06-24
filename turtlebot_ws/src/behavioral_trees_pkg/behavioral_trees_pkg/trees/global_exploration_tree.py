#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import py_trees
from py_trees.composites import Sequence
# Importiamo i nuovi comportamenti del grafo e l'azione di navigazione esistente
from behavioral_trees_pkg.exploration.global_exploration import InitGraphExploration, GetNextGraphNode
from behavioral_trees_pkg.actions.nav2_explore import Nav2Explore
from behavioral_trees_pkg.blackboard_keys import BlackboardKeys

def build_global_exploration_tree() -> py_trees.behaviour.Behaviour:
    """
    Costruisce il sotto-albero dedicato all'esplorazione autonoma tramite grafo topologico.
    """
    # Usiamo memory=True sulla radice. Questo garantisce che il nodo di inizializzazione
    # venga eseguito una sola volta all'avvio. Una volta restituito SUCCESS, l'albero
    # passerà al ramo di navigazione e non tornerà più a reinizializzare il grafo.
    exploration_root = Sequence(name="Global Exploration Tree", memory=False)
    
    # 1. Nodo di Inizializzazione
    # Carica graph.yaml, trova il nodo più vicino a INITIAL_ROBOT_POSE e lo mette in ACTIVE_NAV_GOAL
    init_graph = InitGraphExploration(name="Global Exploration Init Node",
                                      file_g1="graphs/graph1.yaml", 
                                      file_g2="graphs/graph2.yaml")
    
    # 2. Loop continuo di navigazione ed estrazione dei nodi
    # Usiamo memory=False. Quando Nav2 arriva a destinazione (SUCCESS) e il gestore estrae il 
    # prossimo nodo (SUCCESS), la sequenza si resetta e ricomincia da capo applicando il nuovo goal.
    navigation_loop = Sequence(name="Global Exploration Navigation Sequence", memory=False)
    
    # Il robot si muove verso la posa attualmente impostata sulla Blackboard
    nav_action = Nav2Explore(
        name="Global Exploration Navigation Node", 
        pose_key=BlackboardKeys.ACTIVE_NAV_GOAL.value
    )
    
    # Una volta arrivati al nodo, calcola il prossimo arco da percorrere e aggiorna la posa obiettivo
    get_next_node = GetNextGraphNode(name="Global Exploration Get Next Node")
    
    # Collegamento dei figli al loop
    navigation_loop.add_children([nav_action, get_next_node])
    
    # Assemblaggio finale del ramo di esplorazione
    exploration_root.add_children([init_graph, navigation_loop])
    
    return exploration_root