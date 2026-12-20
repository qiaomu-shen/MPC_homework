source ~/work/ptce-venv/bin/activate

https://gitlab.kit.edu/uyzow/practical-tools-for-control-engineers-homework-repo

/home/bern/work/ptce-venv/bin/python

# PTCE Lecture Simulation Framework

Pedestrian–vehicle crossing simulation framework used in the **Practical Tools for Control Engineers** lectures.

The framework is built on **ROS 2** and provides:
- A 2D crossing simulation with a car and a pedestrian
- A GUI for visualization and keyboard control
- A decision-making node

## Overview
This repository contains the ROS 2 packages needed to run an interactive simulation of a pedestrian crossing scenario. The simulation is used in the lectures to demonstrate:

- Basic ROS 2 node and topic structures
- Simple decision-making for traffic scenarios
- Integration of GUI and keyboard control

You are expected to modify the decision-making logic to design and test your own crossing strategy.

## Setup
### Requirements Overview
- Ubuntu 24.04 LTS (native or in WSL2)
- ROS 2 Jazzy (binary install)
- Python 3.12 (default on Ubuntu 24.04)
- Python dependencies: `pygame-ce`, `casadi`, `scipy`, `matplotlib` (installed in a virtual environment)

> **Ubuntu 26.04:** The framework also works on Ubuntu 26.04 with ROS 2 Lyrical (Python 3.14). Follow the same steps and replace `jazzy` with `lyrical` in all commands.

### Install WSL2 (Windows only)
Follow the instructions at this [link](https://learn.microsoft.com/en-us/windows/wsl/install) to install WSL on your Windows machine. Install Ubuntu 24.04 explicitly:
```bash
wsl --install -d Ubuntu-24.04
```

### Install and set up ROS 2
- Follow the official documentation to install ROS 2 Jazzy: [link](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)
- The official [tutorials](https://docs.ros.org/en/jazzy/Tutorials.html) teach the basic concepts of ROS 2 (for your own understanding).

### Install Python tools
```bash
sudo apt install python3-colcon-common-extensions python3-pip python3-venv
```

### Fork the repository on KIT GitLab
To pull the repository from GitLab via HTTPS, you need an access token:
- Log in to GitLab with your KIT account
- Click on your user icon and go to "Edit profile"
- Select "Access tokens" and add a new token: choose a name and select the scopes `read_repository` and `write_repository`
- Save the token (e.g. in a password manager). You will use it as your password every time you push or pull with git

Since you work on your own, first fork this repository by clicking the "Fork" button at the top right. Choose your namespace, YOUR-GIT-NAMESPACE (see image).

<div align="center">
<img src="readmeImg/git_namespace_ptce.jpg" alt="Git Namespace" width="75%">
</div>

### Clone the repository into your workspace
Create a workspace and clone your fork into its `src` folder:
```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone https://gitlab.kit.edu/YOUR-GIT-NAMESPACE/practical-tools-for-control-engineers-homework-repo.git
```
Replace YOUR-GIT-NAMESPACE with your namespace. When asked, enter your username and use the access token as the password.

Check that cloning was successful:
```bash
cd practical-tools-for-control-engineers-homework-repo
git status
```

### Python venv and dependencies
```bash
cd ~/ros2_ws
python3 -m venv --system-site-packages .venv
touch .venv/COLCON_IGNORE
source .venv/bin/activate
pip install --upgrade pip
pip install -r src/practical-tools-for-control-engineers-homework-repo/requirements.txt
```
Notes:
- `--system-site-packages` is required. Without it, the venv cannot see the Python packages that ROS 2 installed via apt, and the nodes crash on `import rclpy` (e.g. `No module named 'typing_extensions'`).
- `COLCON_IGNORE` prevents colcon from scanning the venv folder.
- Do not install `pygame` and `pygame-ce` in the same environment. Both provide the `pygame` module. If `pygame` is already installed, remove it first with `pip uninstall -y pygame`.

### Working with Visual Studio Code
If you open Visual Studio Code in your Windows workspace, the packages installed in the virtual environment will not be recognized. To fix this:
- Build and source the workspace once (see below)
- Open VS Code from the WSL command line (with the venv active):
```bash
code .
```
This installs the VS Code server in your WSL environment and connects to your running WSL distribution. If VS Code does not pick the right Python interpreter automatically, open a Python file, click the interpreter selection at the bottom right of the window, and choose the one in `~/ros2_ws/.venv`.

## Build and source
```bash
cd ~/ros2_ws
source .venv/bin/activate
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
```

## Run the simulation
In every new terminal:
```bash
cd ~/ros2_ws
source .venv/bin/activate
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch crossing_gui_ros2 start_simulation_launch.py
```
Always launch from `~/ros2_ws`, because the plots are saved relative to the current directory.

The GUI window will show up:

<div align="center">
<img src="readmeImg/Simulation_Crossing.png" alt="Simulation Crossing" width="75%">
</div>

The upper part shows the current simulation scene.

The lower part, "Pedestrian keyboard control", has these main functions:
- **Reset** button to reset the scene.
- **Start LOG** to start recording the scene. Afterwards the plot is saved to `~/ros2_ws/src/results/documentation/plots/plot_xxx.pdf`.
- The six **blue buttons** simulate different crossing scenarios. Each scenario automatically starts a log and saves the plot when it is finished.
- With the keys shown in the GUI, you can set the pedestrian speed and intention value manually.
- Press Escape to close the window.

Hints:
- The logging node needs a few seconds after its service has been called. Please wait until a message appears in the console or the text on the logging button changes.
- With `rqt_graph` you can see the connections between the nodes. See the ROS 2 tutorials on how to use rqt_graph.
- If the plot window of the log node does not appear in WSL, run `export QT_QPA_PLATFORM=xcb` before launching.

If the window is too large for your screen, you can adjust the scaling of the simulation surface in
`src/practical-tools-for-control-engineers-homework-repo/crossing_gui_ros2/config/params.yaml`.
Change the `pixel_per_meter` parameter to make only the simulation (road, car and pedestrian) smaller or larger. Run `colcon build` again afterwards so that the change is installed.

## Getting started with Git
### Configure your Git username and email
```bash
git config --global user.name "uxxxx"
git config --global user.email "uxxxx@student.kit.edu"
```

### Create local branches that track remote branches
Follow the instructions in the lecture to create a **Git issue** and a **development-related branch**.

Connect your local `main` to the remote `main`:
```bash
git branch -u origin/main main
```
Fetch the remote branches and create a local branch that tracks your remote work branch (e.g. `test-work-branch`):
```bash
git fetch origin
git checkout -t origin/test-work-branch
```
Later, switch to your work branch with:
```bash
git checkout test-work-branch
```

## Project structure
The following graphic shows the structure of the ROS environment, i.e. how the nodes (blue background) are connected and interact with each other.

<div align="center">
<img src="readmeImg/Simulation_Environment.png" alt="Simulation Environment" width="75%">
</div>

## Homework
Implement a model predictive controller (MPC) in
`decision_making_package/decision_making_package/decision_making_node.py`.
Replace the call to `simple_controller_and_publish()` in `timer_callback` with
your MPC. Do not use the example simple P controller or its index-based rules
as your solution.

The pedestrian callback updates `self.vehicle` and `self.pedestrian` with
position and velocity relative to the crossing. The timer starts controlling
after crossing data arrives; pedestrian data may not yet be available. Publish
your desired acceleration and display text using `EhmiDecisionResult` on
`negotiation_node/out/decision_result`, as the example controller does. The
vehicle control node forwards that result to the simulation.

The provided P controller is only a starting example, not an MPC. Test your
controller in the simulation's crossing scenarios.