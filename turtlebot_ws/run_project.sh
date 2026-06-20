#!/bin/bash

# =========================================================================
# CONFIGURAZIONI GENERALI (Auto-rilevate)
# =========================================================================
TB4_IP="192.168.0.54"

# Trova dinamicamente la cartella esatta in cui si trova questo script
SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" &> /dev/null && pwd )"

# Assegna i percorsi basandosi sulla posizione dello script
WS_SETUP="$SCRIPT_DIR/install/setup.bash"
MAP_PATH="$SCRIPT_DIR/src/map/diem_map.yaml"
SCRIPTS_FOLDER="$SCRIPT_DIR/../scripts"
NAV2_CUSTOM_PATH="$HOME/Scrivania/Intelligent_robot_navigation_project/turtlebot_ws/src/behavioral_trees_pkg/config/nav2_custom.yaml"
RVIZ_CONFIG_PATH="$HOME/Scrivania/Intelligent_robot_navigation_project/turtlebot_ws/src/behavioral_trees_pkg/configs/config.rviz"

# =========================================================================
# COLORI PER L'OUTPUT TERMINALE
# =========================================================================
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
CYAN='\033[0;36m'
RED='\033[0;31m'
NC='\033[0m'

# =========================================================================
# FUNZIONE PER APRIRE UN NUOVO TERMINALE (FINESTRA SEPARATA)
# =========================================================================
launch_in_terminal() {
    local TITLE=$1
    local CMD=$2

    # --window forza l'apertura di un terminale totalmente indipendente
    gnome-terminal --window --title="$TITLE" -- bash -c "
        source /opt/ros/humble/setup.bash; 
        source '$WS_SETUP'; 
        echo -e '\e[1;36m=== $TITLE ===\e[0m'; 
        $CMD; 
        echo -e '\e[1;31m[Nodo Terminato]\e[0m'; 
        exec bash
    "
}

# =========================================================================
# GESTIONE ARRESTO PULITO
# =========================================================================
trap 'echo -e "\n${RED}🛑 Chiusura forzata di tutti i nodi...${NC}"; pkill -f "turtlebot4"; pkill -f "behavioral_trees_pkg"; exit' SIGINT

echo -e "${CYAN}=========================================${NC}"
echo -e "${CYAN} 🤖 Avvio Sistema TurtleBot4 (Finestre Separate) ${NC}"
echo -e "${CYAN}=========================================${NC}\n"

# Verifica che il workspace sia stato compilato
if [ ! -f "$WS_SETUP" ]; then
    echo -e "${RED}❌ ERRORE: File setup.bash non trovato in: $WS_SETUP${NC}"
    echo -e "Assicurati di aver fatto 'colcon build' dentro turtlebot_ws!"
    exit 1
fi

# =========================================================================
# 1. Riavvio servizi TurtleBot
# =========================================================================
echo -e "${YELLOW}[1/5] Riavvio dei servizi TurtleBot4 su IP: ${TB4_IP}...${NC}"
if [ -d "$SCRIPTS_FOLDER" ]; then
    pushd "$SCRIPTS_FOLDER" > /dev/null
    #bash turtlebot4_restart_services.bash "$TB4_IP"
    popd > /dev/null
else
    echo -e "${RED}❌ ERRORE: Cartella scripts non trovata in: $SCRIPTS_FOLDER${NC}"
    exit 1
fi
sleep 2

# =========================================================================
# 2. Localizzazione
# =========================================================================
echo -e "${YELLOW}[2/5] Avvio Localizzazione in una nuova finestra...${NC}"
if [ ! -f "$MAP_PATH" ]; then
    echo -e "${RED}❌ ERRORE: Mappa non trovata in: $MAP_PATH${NC}"
    exit 1
fi
launch_in_terminal "Localizzazione" "ros2 launch turtlebot4_navigation localization.launch.py map:='$MAP_PATH'"
sleep 3

# =========================================================================
# 3. Nav2
# =========================================================================
echo -e "${YELLOW}[3/5] Avvio Nav2 in una nuova finestra...${NC}"
launch_in_terminal "Stack Nav2" "ros2 launch turtlebot4_navigation nav2.launch.py params_file:=$NAV2_CUSTOM_PATH"
sleep 6

# =========================================================================
# 4. RViz
# =========================================================================
echo -e "${YELLOW}[4/5] Avvio RViz in una nuova finestra...${NC}"
launch_in_terminal "RViz2" "ros2 launch /home/thatsrux/Scrivania/Intelligent_robot_navigation_project/turtlebot_ws/src/behavioral_trees_pkg/launch/custom_view_robot.launch.py config:=$RVIZ_CONFIG_PATH"
sleep 2

# =========================================================================
# 5. Nodi Custom (Visione e Behavior Tree)
# =========================================================================
echo -e "${YELLOW}[5/5] Avvio nodi custom in nuove finestre...${NC}"
launch_in_terminal "Visione ArUco" "ros2 run behavioral_trees_pkg aruco_tf_bridge"
sleep 2
launch_in_terminal "Behavior Tree" "ros2 run behavioral_trees_pkg main_tree"

echo -e "\n${GREEN}=====================================================================${NC}"
echo -e "${GREEN} ✅ Tutte le finestre sono state aperte!${NC}"
echo -e "${YELLOW} 💡 TIP: Lo script ora rimarrà in attesa. Premi Ctrl+C QUI per chiudere tutto.${NC}"
echo -e "${GREEN}=====================================================================${NC}"

# Loop infinito che mantiene lo script "appeso" permettendoti di usare Ctrl+C
while true; do
    sleep 1
done
