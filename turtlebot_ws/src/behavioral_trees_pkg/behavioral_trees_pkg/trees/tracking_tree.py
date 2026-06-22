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
    Sotto-albero di inseguimento.

    Struttura intenzionalmente minimale: una Sequence con una sola
    condizione di guardia + l'azione di navigazione.

    La gestione delle occlusioni NON è implementata qui:
    se TARGET_DETECTED torna False, la Sequence fallisce immediatamente,
    Nav2Follow.terminate() cancella il goal su Nav2 (robot fermo),
    e il controllo torna al Main_Control_Loop che attiva l'esplorazione.

    Il recovery con filtro di Kalman verrà aggiunto in seguito come
    ulteriore ramo nel Main_Control_Loop, tra inseguimento ed esplorazione.
    """

    tracking_root = Sequence(name="Inseguimento_Attivo", memory=False)

    # Condizione: il target è visibile in questo tick?
    # Se False → FAILURE immediato → terminate() su Nav2Follow → robot fermo
    check_target_visible = CheckBlackboardVariableValue(
        name="Target_Visibile?",
        check=ComparisonExpression(
            variable=BlackboardKeys.TARGET_DETECTED.value,
            value=True,
            operator=operator.eq,
        ),
    )

    # Imposta il flag per ricordarci che stiamo inseguendo
    set_local_explo_flag = SetBlackboardVariable(
        name="Set_Flag_Mini_Esplorazione",
        variable_name=BlackboardKeys.LOCAL_EXPLORATION_PENDING.value,
        variable_value=True,
        overwrite=True
    )

    # Azione: segue il target con goal continuo e replan automatico
    nav2_follow = Nav2Follow(name="Nav2_Follow_Target")

    tracking_root.add_children([check_target_visible, set_local_explo_flag, nav2_follow])

    return tracking_root