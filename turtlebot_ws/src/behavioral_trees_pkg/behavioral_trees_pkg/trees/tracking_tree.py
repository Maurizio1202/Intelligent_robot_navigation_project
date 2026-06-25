#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import operator
import py_trees

from py_trees.composites import Sequence
from py_trees.behaviours import CheckBlackboardVariableValue, SetBlackboardVariable
from py_trees.common import ComparisonExpression
from behavioral_trees_pkg.blackboard_keys import BlackboardKeys
from behavioral_trees_pkg.actions.nav2_follow import Nav2Follow

def build_tracking_tree() -> py_trees.behaviour.Behaviour:

    """
    Costruisce l'albero comportamentale per il tracking del robot.
    """
    
    tracking_root = Sequence(name="Follow Target Tree", memory=False)

    check_target_visible = CheckBlackboardVariableValue(
        name="Target Detection Node",
        check=ComparisonExpression(
            variable=BlackboardKeys.TARGET_DETECTED.value,
            value=True,
            operator=operator.eq,
        ),
    )

    set_local_explo_flag = SetBlackboardVariable(
        name="Local Search Flag Node",
        variable_name=BlackboardKeys.LOCAL_EXPLORATION_PENDING.value,
        variable_value=True,
        overwrite=True
    )
    
    reset_zone_name = SetBlackboardVariable(
        name="Local Search Reset Zone Node",
        variable_name=BlackboardKeys.ACTIVE_ZONE_NAME.value,
        variable_value="",
        overwrite=True
    )

    reset_global_init = SetBlackboardVariable(
        name="Local Search Reset Global Init Node",
        variable_name=BlackboardKeys.GLOBAL_EXPLORATION_INITIALIZED.value,
        variable_value=False,
        overwrite=True
    )

    nav2_follow = Nav2Follow(name="Follow Target Navigation Node")
    
    tracking_root.add_children([
        check_target_visible, 
        set_local_explo_flag, 
        reset_zone_name, 
        reset_global_init,
        nav2_follow
    ])

    return tracking_root