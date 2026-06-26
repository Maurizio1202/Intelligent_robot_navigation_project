# 🤖 Intelligent Robot Navigation Project (TurtleBot4)

Questo progetto implementa un sistema avanzato di navigazione autonoma e inseguimento per il **TurtleBot4**, sfruttando **ROS2 Humble**, **Nav2** e i **Behavior Trees**. Il robot è in grado di esplorare un ambiente mappato, individuare un target specifico (tramite marker ArUco) e inseguirlo in modo reattivo, adattando il proprio comportamento in base al contesto e alla perdita del segnale visivo.

---

## 🛠️ Tech Stack

- **ROS2 Humble**: Framework middleware principale per la comunicazione tra i nodi (pub/sub, service, action).
- **TurtleBot4 & Nav2**: Piattaforma robotica di base, unita allo stack di Navigation2 per la localizzazione (AMCL), la pianificazione globale e il controllo locale.
- **PyTrees (`py_trees_ros`)**: Libreria per l'implementazione della logica decisionale tramite Behavior Trees, garantendo reattività, modularità e una chiara gerarchia dei task.
- **OpenCV & Oak-D Camera**: Utilizzati per la computer vision e la percezione spaziale, in particolare per il rilevamento real-time di marker **ArUco** (`aruco_tf_bridge.py`).
- **Filtro di Kalman**: Implementato all'interno del modulo di tracking visivo per stimare la posizione del target e gestire occlusioni temporanee o perdite repentine di segnale.

---

## 🧠 Architettura del Sistema (Behavior Tree)

La logica decisionale ("il cervello") del robot è modellata in un albero comportamentale asincrono, strutturato per dare sempre priorità alle azioni più critiche. L'architettura è modulare e facilmente scalabile.

L'albero principale (`TurtleBot4 Behavior Tree`) esegue parallelamente due macro-rami:
1. **Perception Tree**: Gestisce costantemente la lettura dei sensori (rilevamento target, stato di navigazione) e aggiorna la **Blackboard** (memoria condivisa dell'albero).
2. **Main Control Tree**: Un selettore reattivo (`Selector` con `memory=False`) che valuta i comportamenti a ogni esecuzione (tick a 10 Hz), garantendo un'interruzione istantanea dei task a bassa priorità se si verifica una condizione più importante.

### I Tre Stati di Comportamento

Il Main Control Tree si divide in 3 rami prioritari gestiti tramite costrutti di *EternalGuard*:

1. 🔴 **Follow Target (Priorità Alta)**
   - **Condizione:** Il target è attualmente visibile (`TARGET_DETECTED == True`).
   - **Azione:** Il robot si muove verso il target. Qualsiasi memoria di esplorazione passata viene cancellata. Viene preparato il sistema alla potenziale perdita del target abilitando un flag per la ricerca locale (`LOCAL_EXPLORATION_PENDING = True`).

2. 🟡 **Local Search (Priorità Media)**
   - **Condizione:** Il target è stato perso (il timeout del filtro di Kalman è scaduto) e un'esplorazione locale è necessaria.
   - **Azione:** Il robot avvia una ricerca mirata in un'area limitata (zona locale) intorno all'ultima posizione nota del target. Il sistema sceglie in modo intelligente i bivi o i punti di passaggio calcolando la similarità coseno con l'ultima traiettoria di fuga nota.

3. 🟢 **Global Exploration (Priorità Bassa)**
   - **Condizione:** L'esplorazione locale è terminata senza successo.
   - **Azione:** Il robot passa all'esplorazione completa della mappa globale. Calcola dinamicamente i nodi/aree non visitate più vicine e naviga verso di esse. Non appena il target viene rilevato, questo task si interrompe istantaneamente per tornare alla fase di Follow Target.

---

## 🚀 Come avviare il progetto

Prima di eseguire i comandi, assicurarsi che i servizi del TurtleBot4 siano attivi e che il robot sia sganciato dalla dock-station per muoversi liberamente.

1. **Sincronizzazione orario (consigliata):**
   ```bash
   sudo ntpdate ntp.unisa.it
   ```

2. **Riavvio servizi TurtleBot4 e accensione camera:**
   ```bash
   # Navigare nella cartella scripts del progetto per riavviare i servizi
   bash turtlebot4_restart_services.bash 192.168.0.54
   ```

3. **Lancio Navigazione e Localizzazione (Nav2):**
   Avviare il server di navigazione con i parametri custom e la mappa corretta:
   ```bash
   cd ~/Intelligent_robot_navigation_project/turtlebot_ws/src/map/
   ros2 launch turtlebot4_navigation localization.launch.py map:=diem_map.yaml
   ros2 launch turtlebot4_navigation nav2.launch.py params_file:=~/Intelligent_robot_navigation_project/turtlebot_ws/src/behavioral_trees_pkg/configs/nav2_custom.yaml
   ros2 launch turtlebot4_viz view_robot.launch.py
   ```

4. **Avvio dei nodi del Progetto:**
   Aprire due nuovi terminali e lanciare i nodi in parallelo:
   ```bash
   ros2 run behavioral_trees_pkg aruco_tf_bridge
   ros2 run behavioral_trees_pkg main_tree
   ```
   *(Oppure, lanciare l'intero stack progettuale tramite launch file):*
   ```bash
   ros2 launch behavioral_trees_pkg launch_project.launch.py
   ```

---

## 📁 Struttura della Repository

- **`scripts/`**: Script bash utili per il setup del networking, l'installazione di pacchetti e la configurazione dell'ambiente.
- **`turtlebot_ws/`**: Workspace ROS2 principale del progetto.
  - **`src/behavioral_trees_pkg/`**: Core del progetto. Contiene il codice Python dell'albero comportamentale (`main_tree.py`), i sottonodi (`trees/`, `actions/`, `exploration/`), la logica di percezione visiva (`vision/`) e i file di configurazione (`configs/`).
  - **`src/map/`**: File della mappa utilizzata dal sistema di navigazione (`diem_map.yaml`).
- **`comandi_turtlebot.txt`**: Elenco sintetico di comandi base per l'operatività del TurtleBot4.
- **`requirements.txt`**: Istruzioni su come inizializzare `rosdep` e installare le dipendenze di ROS necessarie.