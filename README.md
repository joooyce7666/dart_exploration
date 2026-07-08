# DART: Dual-level Autonomous Topological Routing for Efficient Exploration in Structured Environments

This repository implements the framework described in the paper:

**DART: Dual-level Autonomous Topological Routing for Efficient Exploration in Structured Environments**

---

## 📌 Overview

DART is a dual-level topological exploration framework for autonomous robotic exploration in structured environments.

The key ideas include:

- **Low-level Topological Graph (LTG)**: Models local traversability and filters unreachable or redundant frontiers  
- **High-level Topological Graph (HTG)**: Captures global structure and region-level exploration states  
- **Dual-level decision making**: Improves exploration efficiency and reduces backtracking in structured scenes  

The system is implemented in ROS on Ubuntu 20.04 and integrates SLAM and navigation modules.

---

## 📦 Dependencies

Before building this project, you must install the required ROS packages:

```bash
cd ~/catkin_ws/src

git clone https://github.com/joooyce7666/robot_navigation.git
git clone https://github.com/joooyce7666/nanorobot_description.git
```

### Package description:

- `robot_navigation`: SLAM (Gmapping) + motion planning stack  
- `nanorobot_description`: robot model and simulation environment  

---

## ⚙️ Environment Setup

Add the following lines to your `~/.bashrc`:

```bash
export BASE_TYPE=NanoRobot
export CAMERA_TYPE=usb70
export LIDAR_TYPE=ydlidar
```

Then apply:

```bash
source ~/.bashrc
```

---

## 🔨 Build Instructions

```bash
cd ~/catkin_ws
catkin_make
source devel/setup.bash
```

---

## 🚀 Run Instructions

### Step 1: Launch SLAM + Simulation

```bash
roslaunch robot_navigation robot_slam_laser.launch
```

This will start:

- Robot simulation environment  
- Gmapping SLAM  
- Basic navigation framework  

---

### Step 2: Launch DART Exploration

In a new terminal:

```bash
roslaunch dart_exploration dart_exploration.launch
```

After launching:

- Robot begins autonomous exploration  
- Frontiers are extracted and filtered via LTG  
- Global strategy is guided by HTG  
- Exploration continues until full coverage is achieved  

---

## 🎥 Demo Video

https://youtu.be/Yg1cmNI6YQY

(Click to watch full experimental demonstration)

---

## 👥 Authors

Qiming Wang  
Yulong Gao  
Xiangyan Kong  
Yijiao Sun  
Chenghao Shi  

---

## 🏛️ Affiliations

School of Electronics and Information Engineering  
Harbin Institute of Technology (HIT), Harbin, China  

School of Electronics and Information Engineering  
Harbin Institute of Technology (HIT), Shenzhen, China  

College of Intelligence Science and Technology  
National University of Defense Technology (NUDT), Changsha, China  

---

## 📄 Citation

If you use this work, please cite:

DART: Dual-level Autonomous Topological Routing for Efficient Exploration in Structured Environments
