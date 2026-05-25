#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import py_trees
from py_trees.composites import Sequence
from py_trees.behaviours import Running

def build_exploration_tree() -> py_trees.behaviour.Behaviour:
    """
    Costruisce il sotto-albero dedicato all'esplorazione autonoma.
    Questo ramo viene eseguito quando il target non è rilevato.
    """
    
    # Usiamo una Sequence: le azioni di esplorazione devono essere eseguite in ordine
    # memory=False significa che se la sequenza viene interrotta (preempted), 
    # la prossima volta ripartirà dal primo nodo, non da dove si era fermata.
    # (Potrai cambiare in True se vuoi che riprenda dall'ultimo waypoint interrotto)
    exploration_root = Sequence(name="Esplorazione_Mappa", memory=False)
    
    # -------------------------------------------------------------------------
    # TODO FUTURO: Qui inserirai il nodo ROS 2 custom (es. NavigateThroughPoses) 
    # che prenderà i waypoint di esplorazione dalla mappa nota.
    # -------------------------------------------------------------------------
    
    # Per ora, usiamo un nodo fittizio che simula l'azione e restituisce sempre RUNNING
    # In questo modo l'albero rimane attivo e il robot "pensa" di star navigando
    mock_nav_action = Running(name="Esplorando_Waypoint...")
    
    # Aggiungiamo l'azione alla sequenza
    exploration_root.add_children([mock_nav_action])
    
    return exploration_root