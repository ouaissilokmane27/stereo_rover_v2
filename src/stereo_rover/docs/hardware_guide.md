# Guide de Réalisation — Robot Autonome Stéréovision

## 1. Liste du Matériel

| Composant | Qté | Prix approx. | Notes |
|-----------|-----|-------------|-------|
| Raspberry Pi 4B 8GB | 1 | 75€ | Ubuntu 22.04 Server |
| ESP32-CAM + OV2640 | 2 | 8€ × 2 | Caméras stéréo |
| Arduino Nano | 1 | 5€ | Contrôle moteurs PID |
| L298N | 1 | 4€ | Driver 2 moteurs |
| JGA370 12V 915RPM + encodeur | 2 | 15€ × 2 | 11 PPR, réduction 34:1 |
| Roues 60-65mm | 2 | 5€ | Adaptées pour JGA370 |
| Roulettes pivot (caster) | 2 | 3€ × 2 | Avant et arrière |
| Batterie Li-Po 3S 11.1V 5000mAh | 1 | 25€ | Alimentation 12V |
| Régulateur Step-Down 12V→5V 3A | 1 | 4€ | Pour RPi via GPIO |
| Câblage, connecteurs Dupont | — | 5€ | |
| Support stéréo (alu ou 3D print) | 1 | 5€ | Baseline 79.1mm |
| Châssis (alu/acrylique/3D print) | 1 | 15€ | 600×450mm |
| MPU-6050 (optionnel) | 1 | 3€ | IMU 6 axes |
| **TOTAL** | | **~200€** | |

---

## 2. Schéma de Câblage

```
┌─────────────────────────────────────────────────────────────────────┐
│                        BATTERIE Li-Po 3S 11.1V                     │
│                              │                                      │
│              ┌───────────────┼───────────────┐                      │
│              │               │               │                      │
│              ▼               ▼               ▼                      │
│     ┌─────────────┐   ┌───────────┐   ┌───────────┐               │
│     │   L298N     │   │ Rég. 5V   │   │ Rég. 5V   │               │
│     │  (12V in)   │   │ (→ RPi)   │   │ (→ ESP32) │               │
│     └──────┬──────┘   └─────┬─────┘   └─────┬─────┘               │
│            │                │               │                       │
│     ┌──────┴──────┐   ┌─────┴─────┐   ┌─────┴─────────────┐       │
│     │ 6 fils PWM  │   │           │   │                   │       │
│     │ + direction │   │  RPi 4B   │   │  ESP32-CAM ×2     │       │
│     ▼             │   │  8GB RAM  │   │  (WiFi 2.4GHz)    │       │
│ ┌────────┐        │   │           │   │                   │       │
│ │Arduino │◄─USB───│───┤  Ubuntu   │   │  Gauche: .100     │       │
│ │ Nano   │  Serial│   │  22.04 +  │◄──┤  Droite: .101     │       │
│ └───┬──┬─┘        │   │  ROS2     │   │  WiFi HTTP        │       │
│     │  │          │   │  Humble   │   └───────────────────┘       │
│     │  │          │   └───────────┘                                │
│     ▼  ▼          │                                                │
│  ┌─────┐ ┌─────┐ │                                                │
│  │Mot.G│ │Mot.D│ │  Encodeurs → Arduino (interruptions)           │
│  │+Enc │ │+Enc │ │                                                │
│  └─────┘ └─────┘ │                                                │
└─────────────────────────────────────────────────────────────────────┘
```

---

## 3. Câblage L298N ↔ Arduino Nano

### Moteurs et L298N

| L298N Pin | Arduino Nano Pin | Description |
|-----------|-----------------|-------------|
| ENA | **Pin 5** (PWM) | Vitesse moteur gauche |
| IN1 | **Pin 6** | Direction gauche A |
| IN2 | **Pin 7** | Direction gauche B |
| ENB | **Pin 11** (PWM) | Vitesse moteur droit |
| IN3 | **Pin 8** | Direction droit A |
| IN4 | **Pin 9** | Direction droit B |
| GND | GND | Masse commune |

### Encodeurs

| Encodeur | Arduino Pin | Description |
|----------|------------|-------------|
| ENC_L_A | **Pin 2** (INT0) | Canal A gauche (interruption) |
| ENC_L_B | **Pin 4** | Canal B gauche (sens rotation) |
| ENC_R_A | **Pin 3** (INT1) | Canal A droit (interruption) |
| ENC_R_B | **Pin 12** | Canal B droit (sens rotation) |
| VCC (×2) | 5V | Alimentation encodeurs |
| GND (×2) | GND | Masse encodeurs |

### Connexion Arduino ↔ RPi

```
Arduino Nano  ──────  RPi 4B
   USB Mini-B  ────→  USB-A (/dev/ttyUSB0)
   Baud: 9600
```

### Protocole Serial

```
RPi → Arduino :  L:0.300,R:0.300\n        (commande vitesse m/s)
Arduino → RPi :  ODOM:lv=0.299,rv=0.301,lt=1234,rt=1235\n
```

---

## 4. Installation RPi 4B

### 4.1. Ubuntu 22.04

```bash
# Flasher Ubuntu 22.04 Server sur microSD avec Raspberry Pi Imager
# Configurer WiFi lors du flash

# Après premier boot :
sudo apt update && sudo apt upgrade -y
sudo apt install -y openssh-server htop nano
```

### 4.2. ROS2 Humble

```bash
# Ajouter le dépôt ROS2
sudo apt install software-properties-common
sudo add-apt-repository universe
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
  -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
  http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" \
  | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

sudo apt update
sudo apt install -y ros-humble-ros-base
```

### 4.3. Packages robot

```bash
sudo apt install -y \
  ros-humble-rtabmap-ros \
  ros-humble-nav2-bringup \
  ros-humble-slam-toolbox \
  ros-humble-ros2-control \
  ros-humble-ros2-controllers \
  ros-humble-robot-localization \
  ros-humble-stereo-image-proc \
  ros-humble-depthimage-to-laserscan \
  ros-humble-teleop-twist-keyboard \
  ros-humble-teleop-twist-joy \
  ros-humble-joy \
  ros-humble-image-transport \
  ros-humble-cv-bridge \
  ros-humble-xacro \
  ros-humble-robot-state-publisher \
  python3-pip python3-colcon-common-extensions

pip3 install opencv-python numpy matplotlib pyserial requests
```

### 4.4. Workspace ROS2

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src

# Copier le package stereo_rover ici
# Copier aussi le package stereo_esp32 (caméras ESP32)

cd ~/ros2_ws
colcon build --packages-select stereo_rover stereo_esp32
echo "source ~/ros2_ws/install/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

---

## 5. Configuration WiFi ESP32-CAM

### 5.1. Réseau dédié

Option A — **Hotspot RPi** (recommandé) :
```bash
sudo apt install -y hostapd dnsmasq
# Créer un point d'accès WiFi "stereovision" sur wlan0
# IP RPi : 192.168.1.1
# DHCP : 192.168.1.100 — 192.168.1.110
```

Option B — **Routeur externe** :
- Routeur WiFi 2.4GHz dédié
- SSID : `stereovision` / Mot de passe : `24012003`
- IPs statiques pour les ESP32-CAM

### 5.2. IPs ESP32-CAM

| Module | IP | Rôle |
|--------|-------|------|
| ESP32-CAM Gauche | `192.168.1.100` | Caméra L |
| ESP32-CAM Droite | `192.168.1.101` | Caméra R |
| RPi 4B | `192.168.1.1` | Contrôleur |

### 5.3. Test de connexion

```bash
# Vérifier chaque caméra
curl -s http://192.168.1.100/capture -o /tmp/left.jpg && echo "CAM L OK"
curl -s http://192.168.1.101/capture -o /tmp/right.jpg && echo "CAM R OK"

# Vérifier la latence
ping -c 5 192.168.1.100
# Objectif : < 10 ms
```

### 5.4. Flash ESP32-CAM

```bash
# Installer Arduino IDE ou PlatformIO
# Sélectionner : Board = "AI Thinker ESP32-CAM"
# Upload le firmware CameraWebServer avec :
#   SSID = "stereovision"
#   Password = "24012003"
# Attribuer IP statique dans le code ou via DHCP reservation
```

---

## 6. Flash Arduino Nano

```bash
# Installer Arduino IDE
# Ouvrir : arduino/motor_controller/motor_controller.ino
# Board : Arduino Nano
# Processor : ATmega328P (Old Bootloader)
# Port : /dev/ttyUSB0

# Test communication :
python3 -c "
import serial, time
s = serial.Serial('/dev/ttyUSB0', 9600, timeout=2)
time.sleep(2)  # Attendre reset Arduino
print(s.readline().decode())  # STEREO_ROVER_MOTOR_READY
s.write(b'L:0.100,R:0.100\n')
time.sleep(0.5)
print(s.readline().decode())  # ODOM:lv=...
s.write(b'L:0.000,R:0.000\n')
s.close()
"
```

---

## 7. Build et Lancement

### 7.1. Build

```bash
cd ~/ros2_ws
colcon build --packages-select stereo_rover
source install/setup.bash
```

### 7.2. Simulation VSLAM

```bash
# World par défaut (dépôt)
ros2 launch stereo_rover simulation_vslam.launch.py

# World AWS warehouse
ros2 launch stereo_rover simulation_vslam.launch.py \
  world:=$(ros2 pkg prefix stereo_rover)/share/stereo_rover/worlds/aws_warehouse.world

# Mode localisation (carte existante)
ros2 launch stereo_rover simulation_vslam.launch.py mapping:=false
```

### 7.3. Robot réel

```bash
ros2 launch stereo_rover real_robot.launch.py

# Avec IPs personnalisées
ros2 launch stereo_rover real_robot.launch.py \
  left_url:='http://192.168.1.100/capture' \
  right_url:='http://192.168.1.101/capture'
```

### 7.4. Manette Bluetooth

```bash
# Connecter la manette PS4/Xbox via Bluetooth
sudo bluetoothctl
# > scan on
# > pair XX:XX:XX:XX:XX:XX
# > connect XX:XX:XX:XX:XX:XX
# > trust XX:XX:XX:XX:XX:XX

# Vérifier
ls /dev/input/js*

# Lancer
ros2 launch stereo_rover joy_teleop.launch.py
```

### 7.5. Sauvegarder la carte

```bash
ros2 run nav2_map_server map_saver_cli -f ~/maps/entrepot
# Crée : entrepot.yaml + entrepot.pgm
```

### 7.6. Modes du tracker

```bash
# Évitement (par défaut)
ros2 param set /object_tracker mode "avoid"

# Suivi d'objet vert
ros2 param set /object_tracker mode "object"
ros2 param set /object_tracker color_hue 60

# Suivi de ligne
ros2 param set /object_tracker mode "line"

# Désactiver
ros2 param set /object_tracker enabled false
```

### 7.7. Graphes temps réel

```bash
ros2 run stereo_rover realtime_graphs_node.py
# Ouvre une fenêtre matplotlib avec 4 graphes live
```

---

## 8. Calibration PID Moteurs

### Procédure Ziegler-Nichols simplifiée

1. **Régler Ki=0, Kd=0**
2. **Augmenter Kp** de 0.5 en 0.5 jusqu'à oscillation stable
   - C'est le gain critique **Ku** (typiquement ~3.0 pour JGA370)
   - La période d'oscillation est **Tu**
3. **Calculer :**
   - `Kp = 0.6 × Ku = 1.8`
   - `Ki = 2 × Kp / Tu ≈ 0.9`
   - `Kd = Kp × Tu / 8 ≈ 0.05`

### Valeurs de départ (validées en simulation)

```
Kp = 1.8    Ki = 0.9    Kd = 0.05
```

### Test PID

```bash
# Envoyer une vitesse constante et observer la réponse
python3 -c "
import serial, time
s = serial.Serial('/dev/ttyUSB0', 9600, timeout=2)
time.sleep(2)
s.write(b'L:0.200,R:0.200\n')
for _ in range(50):
    print(s.readline().decode().strip())
    time.sleep(0.05)
s.write(b'L:0.000,R:0.000\n')
s.close()
"
# Les valeurs lv et rv doivent converger vers 0.200 en < 0.5s
```

---

## 9. Procédure de Démarrage — Robot Réel

1. ✅ Vérifier charge batterie (>11.0V)
2. ✅ Brancher la batterie → régulateur → RPi allumé
3. ✅ Attendre boot complet du RPi (~30s)
4. ✅ Allumer les ESP32-CAM (connectées au WiFi automatiquement)
5. ✅ Brancher Arduino Nano via USB
6. ✅ SSH sur le RPi : `ssh ubuntu@192.168.1.1`
7. ✅ Vérifier port Arduino : `ls /dev/ttyUSB*`
8. ✅ Tester caméras :
   ```bash
   curl -s http://192.168.1.100/capture -o /dev/null && echo "L OK"
   curl -s http://192.168.1.101/capture -o /dev/null && echo "R OK"
   ```
9. ✅ Lancer : `ros2 launch stereo_rover real_robot.launch.py`
10. ✅ Depuis PC distant (optionnel) :
    ```bash
    export ROS_DOMAIN_ID=0
    rviz2 -d $(ros2 pkg prefix stereo_rover)/share/stereo_rover/rviz/rtabmap_nav2.rviz
    ```

---

## 10. Dépannage

| Problème | Cause probable | Solution |
|----------|---------------|----------|
| ESP32-CAM timeout | WiFi faible | Rapprocher du routeur, réduire FPS à 5 |
| Arduino /dev/ttyUSB0 absent | Câble USB data manquant | Utiliser câble USB avec data (pas charge) |
| Robot ne bouge pas | Controller non spawné | `ros2 control list_controllers` |
| RTAB-Map "No features found" | Scène textureless | Ajouter des posters/marqueurs visuels |
| Nav2 "Transform timeout" | Délai TF | Augmenter `transform_tolerance` à 2.0 |
| Depth tout noir | Camera pas initialisée | Attendre 5-10s après spawn Gazebo |
| LaserScan vide | stereo_to_scan pas lancé | Vérifier `ros2 node list` |
| Manette non détectée | Bluetooth | `sudo bluetoothctl` → pair + trust |
| PID oscille | Kp trop élevé | Réduire Kp de 20%, augmenter Kd |
| Roues patinent | Friction Gazebo | Augmenter mu1/mu2 dans gazebo_plugins.xacro |
