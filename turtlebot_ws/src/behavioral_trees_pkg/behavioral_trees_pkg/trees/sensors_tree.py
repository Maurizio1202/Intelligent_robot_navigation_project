import py_trees
import py_trees_ros.subscribers
import std_msgs.msg
import geometry_msgs.msg
from behavioral_trees_pkg.blackboard_keys import BlackboardKeys

def build_sensors_tree() -> py_trees.behaviour.Behaviour:
    sensors_root = py_trees.composites.Parallel(
        name="Sensori_In_Ascolto",
        policy=py_trees.common.ParallelPolicy.SuccessOnAll(synchronise=False)
    )
    
    # 1. Ascolta lo STATO del target (True/False)
    vision_status_sync = py_trees_ros.subscribers.ToBlackboard(
        name="Sync_Stato_Visione",
        topic_name="/target_detected_status",
        topic_type=std_msgs.msg.Bool,
        qos_profile=py_trees_ros.utilities.qos_profile_unlatched(),
        blackboard_variables={BlackboardKeys.TARGET_DETECTED.value: "data"}
    )
    
    # 2. Ascolta la POSA del target (X, Y globali)
    vision_pose_sync = py_trees_ros.subscribers.ToBlackboard(
        name="Sync_Posa_Visione",
        topic_name="/target_pose_global",
        topic_type=geometry_msgs.msg.PoseStamped,
        qos_profile=py_trees_ros.utilities.qos_profile_unlatched(),
        # Mappiamo l'intero messaggio alla variabile
        blackboard_variables={BlackboardKeys.TARGET_POSE.value: None} 
    )
    
    sensors_root.add_children([vision_status_sync, vision_pose_sync])
    return sensors_root