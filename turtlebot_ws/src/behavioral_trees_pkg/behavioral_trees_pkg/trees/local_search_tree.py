#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import py_trees

from py_trees.composites import Sequence
from behavioral_trees_pkg.exploration.local_exploration import InitLocalSearch, GetNextZoneNode
from behavioral_trees_pkg.actions.nav2_zone_explore import Nav2ZoneExplore

def build_local_search_tree() -> py_trees.behaviour.Behaviour:

    """
    Costruisce l'albero comportamentale per la ricerca locale del robot.
    """

    root = Sequence(name="Local Search Tree", memory=False)
    
    init_search = InitLocalSearch(name="Local Search Init Node")
    
    nav_zone = Nav2ZoneExplore(name="Local Search Navigation Node")
    
    get_next = GetNextZoneNode(name="Local Search Get Next Node")
    
    root.add_children([init_search, nav_zone, get_next])
    
    return root