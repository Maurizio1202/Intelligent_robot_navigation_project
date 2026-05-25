#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import py_trees
from py_trees.composites import Sequence
from py_trees.behaviours import Running, CheckBlackboardVariableValue
from py_trees.common import ComparisonExpression
import operator

# Importiamo le chiavi sicure che abbiamo creato nel primo file!
from behavioral_trees_pkg.blackboard_keys import BlackboardKeys

def build_tracking_tree() -> py_trees.behaviour.Behaviour:
    """
    Costruisce il sotto-albero dedicato all'inseguimento del target.
    Questo ramo viene eseguito solo quando il target è rilevato (o predetto dal KF).
    """
    
    # Usiamo una Sequence: prima verifichiamo la condizione, poi ci muoviamo.
    # memory=False permette di ricalcolare la condizione a ogni "tick".
    tracking_root = Sequence(name="Inseguimento_Target", memory=False)
    
    # 1. Condizione: Il target è visibile o predetto?
    # Usa il valore dell'Enum TARGET_DETECTED in modo sicuro
    check_target = CheckBlackboardVariableValue(
        name="Target Visibile?",
        check=ComparisonExpression(
            variable=BlackboardKeys.TARGET_DETECTED.value,
            value=True,
            operator=operator.eq
        )
    )
    
    # -------------------------------------------------------------------------
    # TODO FUTURO: Qui andrà sostituito con il tuo Action Client (es. NavigateToPose)
    # che leggerà BlackboardKeys.TARGET_POSE e invierà le coordinate a Nav2.
    # -------------------------------------------------------------------------
    
    # 2. Azione: Simuliamo il movimento continuo verso il target
    mock_track_action = Running(name="Navigando_verso_Target...")
    
    # Assembliamo il sotto-albero aggiungendo prima il check e poi l'azione
    tracking_root.add_children([check_target, mock_track_action])
    
    return tracking_root