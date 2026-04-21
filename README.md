# ME5415 Soft Robotic Gripper Simulation for Food Handling

This repository contains the simulation assets and control code for an ME5415 advanced soft robotics design project. The project studies a soft gripper mounted on a UR5e robot for food handling tasks, with two complementary simulation tracks:

- **ROS / Gazebo / MoveIt**: pick-and-place planning for a UR5e robot, custom food models, and food-specific grasp policies.
- **SOFA soft-body simulation**: finite-element soft gripper deformation with cable-driven actuation and contact-rich grasping examples.

The repository is organized as a portfolio-ready project: the report, demos, simulation scenes, controller code, meshes, and reproducibility notes are all kept together.

## Highlights

- UR5e manipulation scene with tables, a soft gripper, and multiple food objects.
- MoveIt controller services for joint-space, Cartesian, saved-pose, and Cartesian-direction motions.
- Food-specific grasp policy parameters for broccoli, spaghetti, meatball, egg, carrot, sausage, green bean, cookie, and juice bottle scenarios.
- SOFA scene for cable-actuated soft gripper closure around test objects.
- Demo videos and screenshots for quick review without rebuilding the full simulation stack.

## Demo Gallery

### SOFA Soft Gripper

![SOFA egg grasp](soft_gripper_simulation/results/Grab%20an%20egg.png)

![SOFA ball grasp](soft_gripper_simulation/results/Grab%20a%20ball.png)

### ROS / Gazebo Pick-and-Place Videos

| Scenario | Demo |
| --- | --- |
| Broccoli and meatball | [Broccoli&Meatball_Demo.mp4](ros_simulation/videos/Broccoli%26Meatball_Demo.mp4) |
| Green bean and juice | [Greenbean&Juice_Demo.mp4](ros_simulation/videos/Greenbean%26Juice_Demo.mp4) |
| Carrot | [Carrot_Demo.mp4](ros_simulation/videos/Carrot_Demo.mp4) |
| Sausage | [Sausage_Demo.mp4](ros_simulation/videos/Sausage_Demo.mp4) |
| Spaghetti | [Spaghetti_Demo.mp4](ros_simulation/videos/Spaghetti_Demo.mp4) |

## Repository Layout

```text
.
|-- ME5415 Report.pdf
|-- Soft_Gripper.stl
|-- ros_simulation/
|   |-- me5415_design_project/
|   |   |-- README.md
|   |   `-- src/
|   |       |-- me5415_moveit_config/
|   |       `-- me5415_world/
|   `-- videos/
`-- soft_gripper_simulation/
    |-- README.md
    |-- ENVIRONMENT.md
    |-- meshes/
    |-- results/
    |-- scenes/
    `-- scripts/
```

## Quick Start

### 1. Clone with Git LFS

Large binary assets are intended to be stored with Git LFS, including videos, PDFs, STL meshes, and SOFA mesh files.

```bash
git lfs install
git clone <your-repo-url>
cd ME5415-Soft-Robotic-Gripper-Simulation
git lfs pull
```

If you are creating the GitHub repository from this folder for the first time:

```bash
git init
git lfs install
git add .
git commit -m "Initial public project release"
```

### 2. Run the ROS / Gazebo Simulation

The ROS workspace is in `ros_simulation/me5415_design_project`.

```bash
cd ros_simulation/me5415_design_project
catkin_make
source devel/setup.bash
roslaunch me5415_world world.launch
```

In separate terminals:

```bash
source devel/setup.bash
roslaunch me5415_world moveit.launch
```

```bash
source devel/setup.bash
roslaunch me5415_moveit_config robot_controller.launch
```

See [ros_simulation/me5415_design_project/README.md](ros_simulation/me5415_design_project/README.md) for dependency installation, external packages, and controller usage.

### 3. Run the SOFA Soft-Gripper Simulation

```bash
cd soft_gripper_simulation
./run_sofa.sh
```

The provided runner reflects the local macOS SOFA setup used during development. If your SOFA installation lives elsewhere, update `soft_gripper_simulation/run_sofa.sh` or export matching environment variables. See [soft_gripper_simulation/ENVIRONMENT.md](soft_gripper_simulation/ENVIRONMENT.md) for the expected plugins and paths.

## Key Files

- `ros_simulation/me5415_design_project/src/me5415_moveit_config/src/robot_controller.py`: main ROS MoveIt control node and food-specific grasp policies.
- `ros_simulation/me5415_design_project/src/me5415_world/world/me5415.world`: Gazebo world with table and food-object layout.
- `ros_simulation/me5415_design_project/src/me5415_world/models/`: Gazebo model assets for food objects.
- `soft_gripper_simulation/scenes/gripper_scene.py`: SOFA scene for the cable-actuated soft gripper.
- `soft_gripper_simulation/scripts/repair_finger_meshes.py`: mesh preparation helper.
- `ME5415 Report.pdf`: final project report.

## Dependencies

The ROS track was built for:

- Ubuntu 20.04
- ROS Noetic
- Gazebo
- MoveIt
- Universal Robots ROS packages
- Additional Gazebo model/control packages listed in the ROS README

The SOFA track was built for:

- SOFA v25.12
- SofaPython3
- SoftRobots
- Python 3.12 environment matching the local SOFA build

## Notes for GitHub Publishing

- `Soft_Gripper.stl` is larger than GitHub's normal file limit and must be committed through Git LFS.
- Demo videos are also configured for Git LFS to keep the repository usable.
- Generated ROS folders such as `build/`, `devel/`, and `logs/` are intentionally ignored.
- Local SOFA distributions and Python virtual environments are intentionally ignored.

## License

No open-source license has been selected yet. Add a license before inviting reuse or contributions.
