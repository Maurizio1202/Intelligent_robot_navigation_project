#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import py_trees
from py_trees.composites import Sequence
from py_trees.behaviours import CheckBlackboardVariableValue
from py_trees.common import ComparisonExpression
import operator

from behavioral_trees_pkg.blackboard_keys import BlackboardKeys
# Importiamo la nuova azione vera!
from behavioral_trees_pkg.actions.navigate_to_pose import Nav2NavigateToPose

def build_tracking_tree() -> py_trees.behaviour.Behaviour:
    """
    Sotto-albero per l'inseguimento del target.
    """
    tracking_root = Sequence(name="Inseguimento_Target", memory=False)
    
    # 1. Condizione: Il target è visibile?
    check_target = CheckBlackboardVariableValue(
        name="Target Visibile?",
        check=ComparisonExpression(
            variable=BlackboardKeys.TARGET_DETECTED.value,
            value=True,
            operator=operator.eq
        )
    )
    
    # 2. Azione: Invia il comando reale a Nav2
    # Quando l'albero arriva qui, manda le coordinate al TurtleBot 4
    real_track_action = Nav2NavigateToPose(name="Navigando_verso_Target")
    
    # Assembliamo
    tracking_root.add_children([check_target, real_track_action])
    
    return tracking_root