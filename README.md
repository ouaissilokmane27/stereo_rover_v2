# 🤖 Stereo Rover Project (ROS 2 Humble)

Bienvenue dans le dépôt officiel du projet **Stereo Rover**, un robot différentiel autonome conçu de A à Z (matériel et logiciel) pour l'exploration, la cartographie 3D, et la vision par ordinateur. Ce projet a été développé dans le cadre d'un Projet de Fin d'Études (PFE) sous le framework ROS 2 Humble.

---

## 🎯 Objectifs du Projet
Ce projet vise à concevoir un robot low-cost capable de rivaliser avec des robots de recherche professionnels en utilisant des technologies embarquées accessibles :
- **vSLAM (Visual Simultaneous Localization and Mapping) :** Création d'une carte 3D de l'environnement en temps réel.
- **Vision Stéréoscopique :** Calcul de profondeur (Depth) à partir de deux caméras ESP32-CAM (sans utiliser de LiDAR coûteux).
- **Navigation Autonome (Nav2) :** Calcul de trajectoires et évitement d'obstacles dynamiques.
- **Architecture Modulaire :** Conception logicielle permettant d'ajouter facilement des algorithmes d'IA (Suivi d'objets, Line Follower).
- **Simulation Jumeau Numérique :** Simulation 100% fidèle sous Gazebo Classic avec l'environnement AWS Small Warehouse.

---

## 🛠️ Matériel (Hardware)
- **Microprocesseur central :** Raspberry Pi (Master ROS 2)
- **Microcontrôleur bas niveau :** Arduino Nano (Gestion temps réel des moteurs et de l'odométrie)
- **Contrôleur Moteurs :** Module L298N
- **Moteurs :** 2x Moteurs JGA370 (12V, 915 RPM) avec encodeurs à effet Hall
- **Capteurs de Vision :** 2x Modules ESP32-CAM configurés en streaming HTTP synchronisé
- **Capteur inertiel (optionnel) :** MPU-6050

---

## 🏗️ Architecture Logicielle (Packages ROS 2)

L'architecture du projet est strictement divisée en "Couches" pour garantir la stabilité et éviter les conflits de ressources (CPU/RAM) sur la Raspberry Pi.

### 1. La Base (Core)
Ces packages représentent le "corps" du robot. Ils doivent être lancés en premier.
* **`stereo_rover`** : Contient les descriptions physiques du robot (URDF/Xacro), les configurations des contrôleurs, et les fichiers `launch` principaux pour allumer le robot réel ou simulé.
* **`stereo_rover_hardware`** : Plugin C++ personnalisé `SystemInterface`. Il traduit les ordres de vitesses ROS 2 en trames série pour l'Arduino, et convertit les "ticks" des encodeurs en odométrie standard.
* **`stereo_esp32`** : Nœud Python qui capture les flux HTTP des deux ESP32-CAM, les synchronise temporellement, génère les matrices d'intrinsèques (`CameraInfo`), et publie les topics `/image_raw` conformes au standard ROS.
* **`aws_robomaker_small_warehouse_world`** : Environnement Gazebo 3D officiel d'Amazon utilisé pour tester les capacités de navigation du jumeau numérique.

### 2. Les Missions (Applications)
Une fois la base lancée, une (et une seule) mission peut être démarrée.
* **`stereo_rover_nav`** : Gère la génération de la carte via `rtabmap_ros` et la navigation via le framework `Nav2`.
* **`stereo_rover_vision`** : Dédié au traitement d'image avancé. Contient les algorithmes de suivi d'objets (Object Tracking via OpenCV ou YOLO).
* **`stereo_rover_line_follower`** : Algorithme autonome de suivi de ligne utilisant le traitement d'image et un contrôleur PID pour piloter le `cmd_vel`.

---

## 🚀 Guide d'Installation

### Prérequis
- **OS :** Ubuntu 22.04 LTS
- **ROS 2 :** Distribution Humble Hawksbill
- **Dépendances ROS 2 :** `ros2_control`, `gazebo_ros2_control`, `rtabmap_ros`, `nav2`, `robot_localization`, `teleop_twist_joy`.

### Compilation de l'espace de travail
```bash
# Créer l'espace de travail
mkdir -p ~/projet_pfe/src
cd ~/projet_pfe/src

# Cloner l'entrepôt AWS (monde de simulation)
git clone -b ros2 https://github.com/aws-robotics/aws-robomaker-small-warehouse-world.git

# (Assurez-vous que tous les autres packages du projet sont présents dans /src)

# Compiler tout le projet
cd ~/projet_pfe
colcon build --symlink-install

# Sourcer l'environnement
source install/setup.bash
```

---

## 🎮 Commandes d'Exécution

### Étape 1 : Allumer le Robot (Choisir Réel OU Simulé)

**Pour le vrai robot physique :**
Lance la connexion série avec l'Arduino, `ros2_control`, et active le pont Wi-Fi avec les caméras ESP32.
```bash
ros2 launch stereo_rover real_robot.launch.py
```

**Pour le jumeau numérique (Simulation) :**
Ouvre Gazebo dans l'entrepôt AWS, charge le robot, allume la caméra de profondeur virtuelle, et force l'utilisation du temps simulé (`use_sim_time:=true`).
```bash
ros2 launch stereo_rover sim_robot.launch.py
```

---

### Étape 2 : Lancer une Mission

Ouvrez un nouveau terminal et lancez **l'une** des missions suivantes :

**A. Piloter manuellement (Clavier ou Manette)**
```bash
# Clavier
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/diff_drive_controller/cmd_vel_unstamped

# Manette PS4/Xbox
ros2 launch stereo_rover joy_teleop.launch.py
```

**B. Cartographie 3D et Navigation Autonome (vSLAM)**
```bash
# Pour lancer RTAB-Map
ros2 launch stereo_rover_nav vslam_mapping.launch.py
```

**C. Suivi de Ligne**
```bash
ros2 launch stereo_rover_line_follower line_follower.launch.py
```

**D. Suivi d'objets par IA**
```bash
ros2 launch stereo_rover_vision object_tracking.launch.py
```

---

## ⚙️ Configuration Matérielle
* **Baud rate Arduino :** 115200 (ou 9600 selon firmware)
* **Résolution ESP32-CAM :** Forcée dynamiquement en SVGA (800x600) via API HTTP pour optimiser la calibration stéréo.
* **Topics Caméras :**
  - `/stereo_rover/stereo_camera/left/image_raw`
  - `/stereo_rover/stereo_camera/right/image_raw`
  - `/stereo_rover/stereo_camera/depth/image_raw` (Généré par Gazebo en simulation)

---
*Ce projet a été réalisé avec passion dans le but de démocratiser la robotique mobile autonome avancée.*
