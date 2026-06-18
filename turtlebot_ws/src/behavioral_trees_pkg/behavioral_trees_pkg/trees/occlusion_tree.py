#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import py_trees
from py_trees.composites import Sequence
from behavioral_trees_pkg.blackboard_keys import BlackboardKeys

# Importiamo le tue azioni personalizzate
from behavioral_trees_pkg.actions.nav2_explore import Nav2Explore 
from behavioral_trees_pkg.actions.nav2_follow import Nav2Follow

def build_occlusion_tree() -> py_trees.behaviour.Behaviour:
    """
    Sotto-albero per la gestione dell'occlusione.
    Mappa esattamente la tua scaletta temporale.
    """
    # memory=True è CRITICO: l'albero ricorda a che punto è arrivato.
    root = Sequence(name="Gestione_Occlusione", memory=True)

    # --- FASE 1: Finire il goal di Nav2 ---
    # Usiamo Nav2Explore perché si aspetta di arrivare a un punto fisso e restituire SUCCESS.
    # Leggerà TARGET_POSE (l'ultimo punto esatto in cui abbiamo visto l'ArUco).
    finish_last_goal = Nav2Explore(
        name="Raggiungi_Ultimo_Punto_Noto",
        pose_key=BlackboardKeys.TARGET_POSE.value
    )

    # --- FASE 2: Aspetto 2 secondi ---
    # Questo timer parte SOLO DOPO che l'azione precedente ha restituito SUCCESS.
    wait_2s = py_trees.timers.Timer(
        name="Attesa_2_Secondi", 
        duration=2.0
    )

    # --- FASE 3: Inseguimento Kalman per 4 secondi ---
    # Nav2Follow inseguirà in modo dinamico il fantasma creato dal filtro.
    # Il Timeout blocca l'inseguimento dopo 4 secondi esatti (restituendo FAILURE).
    # Il FailureIsSuccess trasforma quel FAILURE in SUCCESS per non far fallire l'intera Sequence.
    kalman_follow = py_trees.decorators.FailureIsSuccess(
        name="Ignora_Timeout",
        child=py_trees.decorators.Timeout(
            name="Timeout_Kalman_4s",
            duration=4.0,
            child=Nav2Follow(
                name="Insegui_Fantasma_Kalman", 
                pose_key=BlackboardKeys.KALMAN_POSE.value  # Nota: usa la nuova chiave Kalman!
            )
        )
    )

    # --- FASE 4: Segnalare che il recupero è fallito ---
    # Impostiamo la variabile a True. Al prossimo tick, il Main Loop vedrà
    # questa variabile e passerà all'esplorazione.
    set_exhausted = py_trees.behaviours.SetBlackboardVariable(
        name="Set_Occlusione_Terminata",
        variable_name=BlackboardKeys.OCCLUSION_EXHAUSTED.value,
        variable_value=True,
        overwrite=True  # <--- AGGIUNTO QUESTO
    )

    # Assembliamo la sequenza
    root.add_children([finish_last_goal, wait_2s, kalman_follow, set_exhausted])
    
    return root