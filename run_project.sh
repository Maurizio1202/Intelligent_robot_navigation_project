#!/bin/bash

# =========================================================================
# GESTIONE ARRESTO PULITO
# Questa riga intercetta il Ctrl+C e uccide tutti i processi in background
# =========================================================================
trap 'echo -e "\n🛑 Arresto di tutti i nodi ROS 2 in corso..."; kill $(jobs -p); exit' SIGINT

echo "========================================="
echo " 🤖 Avvio Sistema TurtleBot4 - Progetto "
echo "========================================="

# 1. Sincronizzazione tempo (Ti chiederà la password di sudo)
echo "[1/6] Sincronizzazione dell'orologio di sistema..."
sudo ntpdate ntp.unisa.it

# 2. Riavvio servizi TurtleBot
echo "[2/6] Riavvio dei servizi TurtleBot4..."
# pushd/popd servono per entrare nella cartella, eseguire lo script e tornare automaticamente dove eri prima
pushd /home/angelo/Intelligent_Robot_Navigation/turtlebot4/scripts > /dev/null || { echo "❌ Cartella turtlebot4/scripts non trovata!"; exit 1; }
bash turtlebot4_restart_services.bash 192.168.0.53
popd > /dev/null

# (Assicurati di aver fatto il source del tuo workspace ROS prima di lanciare questo script,
# oppure aggiungi qui sotto il comando, es: source ~/tuo_workspace/install/setup.bash)
# ---------------------------------------------------------
# NUOVO PASSO: Caricamento del Workspace
# ---------------------------------------------------------
echo "Caricamento del workspace ROS 2..."
source /home/angelo/Intelligent_Robot_Navigation/Intelligent_robot_navigation_project/turtlebot_ws/install/setup.bash
# ---------------------------------------------------------

# 3. Localizzazione
echo "[3/6] Avvio della localizzazione..."
ros2 launch turtlebot4_navigation localization.launch.py map:=/home/angelo/Intelligent_Robot_Navigation/Intelligent_robot_navigation_project/turtlebot_ws/src/map/diem_map.yaml &
sleep 3  # Attendiamo che i server TF si alzino

# 4. Nav2
echo "[4/6] Avvio di Nav2..."
ros2 launch turtlebot4_navigation nav2.launch.py &
sleep 6  # Nav2 è pesante e richiede qualche secondo in più per attivare tutti gli action server

# 5. RViz (Visualizzazione)
echo "[5/6] Avvio di RViz..."
ros2 launch turtlebot4_viz view_robot.launch.py &
sleep 2

# 6. Nodi Custom (Visione e Behavior Tree)
echo "[6/6] Avvio dei nodi comportamentali e visivi..."
ros2 run behavioral_trees_pkg aruco_tf_bridge &
sleep 2
ros2 run behavioral_trees_pkg main_tree &

echo ""
echo "====================================================================="
echo " ✅ Tutti i nodi sono stati lanciati con successo e sono in esecuzione!"
echo " ❌ ATTENZIONE: Premi Ctrl+C IN QUESTO TERMINALE per spegnere tutto."
echo "====================================================================="

# Il comando wait impedisce allo script di terminare subito, mantenendolo in ascolto del Ctrl+C
wait