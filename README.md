# 🤖 Intelligent Robot Navigation Project (TurtleBot4)

This project implements an advanced autonomous navigation and target-following system for the **TurtleBot4**, built on **ROS2 Humble**, **Nav2** and **Behavior Trees**. The robot explores a mapped environment, detects a specific target (an ArUco marker) and follows it reactively, adapting its behavior to the context and to loss of visual contact.

---

## 🛠️ Tech Stack

- **ROS2 Humble**: main middleware framework for communication between nodes (pub/sub, services, actions).
- **TurtleBot4 & Nav2**: the base robotic platform, combined with the Navigation2 stack for localization (AMCL), global planning and local control.
- **PyTrees (`py_trees_ros`)**: library used to implement the decision logic as Behavior Trees, providing reactivity, modularity and a clear task hierarchy.
- **OpenCV & OAK-D camera**: used for computer vision and spatial perception, in particular real-time detection of **ArUco** markers (`aruco_tf_bridge.py`).
- **Kalman filter**: implemented in the visual tracking module to estimate the target's position and handle temporary occlusions or sudden signal loss.

---

## 🧠 System Architecture (Behavior Tree)

The robot's decision logic (its "brain") is modeled as an asynchronous behavior tree, structured to always prioritize the most critical actions. The architecture is modular and easy to extend.

The main tree (`TurtleBot4 Behavior Tree`) runs two branches in parallel:
1. **Perception Tree**: continuously reads the sensors (target detection, navigation status) and updates the **Blackboard** (the tree's shared memory).
2. **Main Control Tree**: a reactive selector (`Selector` with `memory=False`) that re-evaluates the behaviors at every tick (10 Hz), so low-priority tasks are interrupted immediately when a more important condition occurs.

### The Three Behavior States

The Main Control Tree is split into three prioritized branches, each guarded by an *EternalGuard*:

1. 🔴 **Follow Target (high priority)**
   - **Condition:** the target is currently visible (`TARGET_DETECTED == True`).
   - **Action:** the robot moves toward the target. Any previous exploration memory is cleared, and the system prepares for a possible loss of the target by setting a local-search flag (`LOCAL_EXPLORATION_PENDING = True`).

2. 🟡 **Local Search (medium priority)**
   - **Condition:** the target has been lost (the Kalman filter timeout expired) and a local search is needed.
   - **Action:** the robot searches a limited area around the target's last known position. It chooses junctions and waypoints by computing the cosine similarity with the target's last known escape direction.

3. 🟢 **Global Exploration (low priority)**
   - **Condition:** the local search ended without finding the target.
   - **Action:** the robot explores the whole map, dynamically computing the nearest unvisited nodes/areas and navigating toward them. As soon as the target is detected, this task stops immediately and the robot returns to Follow Target.

---

## 🚀 How to Run the Project

Before running the commands, make sure the TurtleBot4 services are active and the robot is undocked so it can move freely.

1. **Time synchronization (recommended):**
   ```bash
   sudo ntpdate ntp.unisa.it
   ```

2. **Restart the TurtleBot4 services and turn on the camera:**
   ```bash
   # From the project's scripts folder, restart the services
   bash turtlebot4_restart_services.bash 192.168.0.54
   ```

3. **Launch navigation and localization (Nav2):**
   Start the navigation server with the custom parameters and the correct map:
   ```bash
   cd ~/Intelligent_robot_navigation_project/turtlebot_ws/src/map/
   ros2 launch turtlebot4_navigation localization.launch.py map:=diem_map.yaml
   ros2 launch turtlebot4_navigation nav2.launch.py params_file:=~/Intelligent_robot_navigation_project/turtlebot_ws/src/behavioral_trees_pkg/configs/nav2_custom.yaml
   ros2 launch turtlebot4_viz view_robot.launch.py
   ```

4. **Start the project nodes:**
   Open two new terminals and run the nodes in parallel:
   ```bash
   ros2 run behavioral_trees_pkg aruco_tf_bridge
   ros2 run behavioral_trees_pkg main_tree
   ```
   *(Or launch the whole project stack with the launch file):*
   ```bash
   ros2 launch behavioral_trees_pkg launch_project.launch.py
   ```

---

## 📁 Repository Structure

- **`scripts/`**: bash scripts for network setup, package installation and environment configuration.
- **`turtlebot_ws/`**: the project's main ROS2 workspace.
  - **`src/behavioral_trees_pkg/`**: the core of the project. It contains the Python code of the behavior tree (`main_tree.py`), its subtrees and nodes (`trees/`, `actions/`, `exploration/`), the visual perception logic (`vision/`) and the configuration files (`configs/`).
  - **`src/map/`**: the map used by the navigation system (`diem_map.yaml`).
- **`comandi_turtlebot.txt`**: a short list of basic TurtleBot4 commands (in Italian).
- **`requirements.txt`**: instructions to initialize `rosdep` and install the required ROS dependencies.
