#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import py_trees
from py_trees.composites import Sequence

from behavioral_trees_pkg.exploration.local_exploration import InitLocalSearch, GetNextZoneNode
from behavioral_trees_pkg.actions.nav2_zone_explore import Nav2ZoneExplore

def build_local_search_tree() -> py_trees.behaviour.Behaviour:
    """
    Sotto-albero dedicato alla ricerca locale (Fallback).
    Si interrompe automaticamente se il nodo GetNextZoneNode decreta la fine della zona,
    abbassando il flag LOCAL_EXPLORATION_PENDING e innescando l'esplorazione globale.
    """
    # memory=False permette al loop di scorrere continuamente tra la navigazione e il calcolo del nodo successivo
    root = Sequence(name="Local Search Tree", memory=False)
    
    # 1. Inizializza la zona (cerca il centro più vicino) - Viene saltato in automatico se già inizializzato
    init_search = InitLocalSearch(name="Local Search Init Node")
    
    # 2. Azione di navigazione fisica (che mantiene lo yaw attuale)
    nav_zone = Nav2ZoneExplore(name="Local Search Navigation Node")
    
    # 3. Calcolo del nodo successivo tramite Similarità Coseno
    get_next = GetNextZoneNode(name="Local Search Get Next Node")
    
    root.add_children([init_search, nav_zone, get_next])
    return root