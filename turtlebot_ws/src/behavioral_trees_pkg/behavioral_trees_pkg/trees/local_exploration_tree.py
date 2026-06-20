import py_trees
from py_trees.composites import Sequence
from py_trees.behaviours import SetBlackboardVariable
from py_trees.timers import Timer
from behavioral_trees_pkg.blackboard_keys import BlackboardKeys

def build_local_exploration_tree() -> py_trees.behaviour.Behaviour:
    # memory=True è cruciale qui, in modo che il timer non si resetti a ogni tick
    root = Sequence(name="Mini_Esplorazione_Locale", memory=True)
    
    # Mockup: Simula l'esplorazione stampando a schermo e attendendo 5 secondi
    mockup_action = Timer(
        name="Mockup_Esplorazione_Zonale_5s", 
        duration=5.0
    )
    
    # Quando l'esplorazione finisce (Success), resettiamo il flag
    reset_flag = SetBlackboardVariable(
        name="Reset_Flag_Mini_Esplorazione",
        variable_name=BlackboardKeys.LOCAL_EXPLORATION_PENDING.value,
        variable_value=False,
        overwrite=True
    )
    
    root.add_children([mockup_action, reset_flag])
    return root