# PTCE Lecture Simulation Framework

Pedestrian–vehicle crossing simulation framework used in the **Practical Tools for Control Engineers** lectures 


The framework is built on **ROS 2** and provides:
- A 2D crossing simulation with car and pedestrian
- A GUI for visualization and keyboard control
- A decision-making node

## Overview
This repository contains the ROS 2 packages needed to run an interactive simulation of a pedestrian crossing scenario. The simulation is used in lectures to demonstrate:

- Basic ROS 2 node and topic structures  
- Simple decision-making for traffic scenarios  
- Integration of GUI and keyboard control  

You are expected to modify the decision-making logic to design and test your own crossing strategy.

## Setup
### Requirements Overview
- Ubuntu 24.04 LTS  
- ROS 2 Jazzy (binary install)
- Python ≥ 3.10 (tested with Python 3.12)  
- Python dependencies: `numpy`, `pygame`, `casadi` — installed in a virtual environment  

### Install WSL2
Using this [link](https://learn.microsoft.com/en-us/windows/wsl/install) follow the instructions on how to install WSL on your windows machine. 

### Install and setup ROS2
- Follow the official documentation to install ROS2: [link](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)
- Official tutorials can be found [here](https://docs.ros.org/en/humble/Tutorials.html). These teach the basic concepts of ROS. (For your own understanding)

### Install Python
```bash
sudo apt install python3-colcon-common-extensions python3-pip
```

### Fork you repository on KIT github
In order to pull the repository from Github, authentification using HTTPS is necessary. Therefore a access token has to be generated:
- Log into GitLab using your Kit account
- Click on the user icon and go to "Edit profile"
- Select "Access tokens" and add new token -> select a name and "api"
- Save the token (in a file or in your notes) as it functions as a password everytime git is used to push and pull your code

Since you have to work on your own, first you have to fork this repository by clicking on right side top, "Fork" button. Choose your namespace, YOUR-GIT-NAMESPACE, see image.


<div align="center">
<img src="readmeImg/git_namespace_ptce.jpg" alt="Git Namespace" width="75%">
</div>

### Clone the repository into your workspace
In the source folder of your workspace clone the forked repository from your personal working space
```
cd ~/ros2_ws/src
git clone https://gitlab.kit.edu/YOUR-GIT-NAMESPACE/practical-tools-for-control-engineers-homework-repo.git
```
Where you have to choose YOUR-GIT-NAMESPACE.
Insert your username and the password which corresponds to the generated access token. 
Use the following lines to check weather the cloning was successfull:
```
cd practical-tools-for-control-engineers-homework-repo
git status
```

### Python venv and dependencies
```
cd ~/ros2_ws
python3 -m venv .venv
source .venv/bin/activate
pip install --upgrade pip
pip install -r src/practical-tools-for-control-engineers-homework-repo/requirements.txt
```

### Working with Visual Studio Code
If you open Visual Studio Code in your Windows workspace, packages installed in the virtual environment will not be recognized. To fix this:
- build and source the workspace once (see below)
- open VSC from the command line (with WSL and venv active) using:
```
code .
```
This will install Visual Studio Code in your WSL environment and automatically connect to your running WSL distribution. If this does not choose the correct python distribution automatically, you can do it manually with an open python file by clicking on the distribution selection on the bottom right of the window. Choose the one from within your venv.

## Build and source
```
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
```

## Run the Simulation
```
cd ~/ros2_ws
source .venv/bin/activate
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch crossing_gui_ros2 start_simulation_launch.py
```

The GUI window will show up:

<div align="center">
<img src="readmeImg/Simulation_Crossing.png" alt="Simulation Crossing" width="75%">
</div>

The upper part is the current simulation scene.

In the lower part, the "Pedestrain keyboard control", these are the main functions:
- **Reset** button to reset the scene.
- **Start LOG** to start recording of the scene. Afterwards the plot is safed into the workspace (ros2_ws/src/results/documentation/plots/plot_xxx.pdf).
- The six **blue buttons** can be used to simulate different scenarios of the crossing. Each scenario also automatically starts a log and saves the plot when it is finished.
- Using the keys shown in the GUI, the pedestrian speed and intention value can be set manually.
- The window can be closed by pressing Escape.

Hints:
- The logging node needs a few seconds after its service has been called. Please be patient and wait until a message is shown in the console or the text on the loggin button changed.
- Using "rqt_graph" the connections between the nodes can be seen. Look up the ROS tutorial on how to use rqt_graph.

If the window is too large for your screen, you can adjust the scaling of the simulation surface in:
src/practical-tools-for-control-engineers-homework-repo/crossing_gui_ros2/config/params.yaml
Adjust the pixel_per_meter parameter to make only the simulation (road, car and pedestrian) smaller or larger.

## Git getting started
### Configure Git username and password
Set username and email:
```
git config --global user.name "uxxxx"
```
```
git config --global user.email "uxxxx@student.kit.edu"
```

### Create local branch to track remote branches
Follow the instruction on the lecture to create a **git-issue** and a **development realated branch**.

Connect main to remote main:
```
git branch -u origin/main main
```
Create other with tracking:
```
git checkout -t origin/main
```
Checkout (change to) work branch
```
git checkout test-work-branch
```

## Project Structure
The following graphic shows the structure of the ROS environment. i.e. how the nodes (blue background) are connected and interact with each other. 

<div align="center">
<img src="readmeImg/Simulation_Environment.png" alt="Simulation Environment" width="75%">
</div>

## Homework
In this task, you will customize the **decision_making_node** to implement a different method for deciding the intersection scenario.

Right now a simple solution is used in order to resolve the problem: If the distance between the pedestrian and the car reaches a certain minimum value the car stops, waits and continues driving. In the homwork you will change the code with your own decision making solution. 


