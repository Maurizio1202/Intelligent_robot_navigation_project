#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import py_trees
from py_trees.composites import Sequence
from py_trees.behaviours import SetBlackboardVariable
from behavioral_trees_pkg.blackboard_keys import BlackboardKeys

from behavioral_trees_pkg.exploration.local_exploration import InitLocalSearch, GetNextZoneNode
from behavioral_trees_pkg.actions.nav2_zone_explore import Nav2ZoneExplore

def build_local_exploration_tree() -> py_trees.behaviour.Behaviour:
    """
    Sotto-albero dedicato alla ricerca locale (Fallback).
    Si interrompe automaticamente se il nodo GetNextZoneNode decreta la fine della zona,
    abbassando il flag LOCAL_EXPLORATION_PENDING e innescando l'esplorazione globale.
    """
    # memory=False permette al loop di scorrere continuamente tra la navigazione e il calcolo del nodo successivo
    root = Sequence(name="Loop_Ricerca_Zona", memory=False)
    
    # 1. Inizializza la zona (cerca il centro più vicino) - Viene saltato in automatico se già inizializzato
    init_search = InitLocalSearch(name="Inizializza_Ricerca_Zona")
    
    # 2. Azione di navigazione fisica (che mantiene lo yaw attuale)
    nav_zone = Nav2ZoneExplore(name="Naviga_Nodo_Zona")
    
    # 3. Calcolo del nodo successivo tramite Similarità Coseno
    get_next = GetNextZoneNode(name="Seleziona_Prossimo_Nodo_Zona")

    # Nodo tecnico: se GetNextZoneNode fallisce (zona completata), questo resetta il flag
    # Nota: questo viene eseguito solo come recovery dal Main Tree, ma è utile tenerlo come safety
    reset_flag = SetBlackboardVariable(
        name="Reset_Flag_Mini_Esplorazione",
        variable_name=BlackboardKeys.LOCAL_EXPLORATION_PENDING.value,
        variable_value=False,
        overwrite=True
    )
    
    root.add_children([init_search, nav_zone, get_next])
    return root