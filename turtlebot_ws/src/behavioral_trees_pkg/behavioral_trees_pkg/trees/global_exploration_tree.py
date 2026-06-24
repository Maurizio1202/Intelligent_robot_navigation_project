#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import py_trees

from py_trees.composites import Sequence
from behavioral_trees_pkg.exploration.global_exploration import InitGraphExploration, GetNextGraphNode
from behavioral_trees_pkg.actions.nav2_explore import Nav2Explore
from behavioral_trees_pkg.blackboard_keys import BlackboardKeys

def build_global_exploration_tree() -> py_trees.behaviour.Behaviour:
    exploration_root = Sequence(name="Global Exploration Tree", memory=False)
    
    init_graph = InitGraphExploration(name="Global Exploration Init Node",
                                      file_g1="graphs/graph1.yaml", 
                                      file_g2="graphs/graph2.yaml")
    
    # navigation_loop = Sequence(name="Global Exploration Navigation Sequence", memory=False)
    
    nav_action = Nav2Explore(
        name="Global Exploration Navigation Node", 
        pose_key=BlackboardKeys.ACTIVE_NAV_GOAL.value
    )
    
    get_next_node = GetNextGraphNode(name="Global Exploration Get Next Node")
    
    # navigation_loop.add_children([nav_action, get_next_node])
    
    # exploration_root.add_children([init_graph, navigation_loop])
    
    exploration_root.add_children([init_graph, nav_action, get_next_node])
    return exploration_root