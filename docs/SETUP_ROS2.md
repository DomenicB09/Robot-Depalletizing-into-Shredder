# Einrichtung ROS 2 Humble + MoveIt (Windows über WSL2)

ROS 2 Humble läuft auf Ubuntu 22.04. Unter Windows am einfachsten mit WSL2 (RViz läuft über WSLg direkt als Fenster).

## 1. Ubuntu 22.04 in WSL2

In PowerShell (als Administrator):

```powershell
wsl --install -d Ubuntu-22.04
```

Neustart, Benutzer anlegen, dann alle weiteren Befehle im Ubuntu-Terminal.

## 2. ROS 2 Humble + MoveIt

```bash
sudo apt update && sudo apt install -y software-properties-common curl git
sudo add-apt-repository universe
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu jammy main" \
  | sudo tee /etc/apt/sources.list.d/ros2.list
sudo apt update
sudo apt install -y ros-humble-desktop ros-humble-moveit ros-humble-ros2-control ros-humble-ros2-controllers \
  ros-humble-joint-state-publisher ros-humble-xacro python3-colcon-common-extensions python3-pip
echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
echo "export LC_NUMERIC=en_US.UTF-8" >> ~/.bashrc      # laut AgileX noetig bei deutscher Locale
source ~/.bashrc
```

## 3. Projekt bauen

```bash
git clone <euer-repo> piper-depalletizing && cd piper-depalletizing
tools/fetch_agilex.sh                       # offizielle AgileX-Pakete, feste Version
cd ros2_ws && colcon build && source install/setup.bash && cd ..
pip install -r requirements-sim.txt         # MuJoCo + Kollisionspruefung
python simulation/setup_models.py           # PiPER-Modell fuer MuJoCo
```

## 4. Prüfen

```bash
ros2 launch piper_with_gripper_moveit demo.launch.py   # AgileX-Demo: Arm in RViz ziehen
ros2 launch piper_depal ziel1_sim.launch.py            # unser Ziel 1 mit RViz
python run_tests.py --ros                              # alle Tests
```

## Alternative ohne Ubuntu 22.04: RoboStack (conda)

So wurde die Simulation ursprünglich aufgesetzt (läuft auf jedem Linux, auch Ubuntu 24.04):

```bash
micromamba create -n ros -c robostack-humble -c conda-forge ros-humble-ros-base ros-humble-moveit \
  ros-humble-xacro ros-humble-robot-state-publisher ros-humble-joint-state-publisher ros-humble-ros2-control \
  ros-humble-ros2-controllers ros-humble-pilz-industrial-motion-planner colcon-common-extensions pytest
micromamba activate ros
```

Hinweis: In dieser Umgebung die MuJoCo-Nachprüfung mit einem separaten Python starten:
`SIM_PYTHON=/usr/bin/python3 tools/run_ziel1_sim.sh`.

## Später: echter Arm unter ROS

Der AgileX-Treiber (`ros2_ws/src/agilex/piper`) nutzt SocketCAN. Unter WSL2 muss der USB-CAN-Adapter
mit `usbipd` an Linux durchgereicht werden (Kernel braucht das Modul `gs_usb`). Alternativ ein natives
Ubuntu-Gerät im Labor verwenden. Danach:

```bash
bash ros2_ws/src/agilex/piper/can_activate.sh can0 1000000
ros2 launch piper start_single_piper.launch.py
```
