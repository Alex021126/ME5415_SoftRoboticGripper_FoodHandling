# ROS / Gazebo / MoveIt Simulation

This catkin workspace simulates a UR5e robot with a soft gripper in Gazebo and MoveIt. It includes the robot/world packages, custom food-object models, controller services, and task scripts used for the ME5415 soft robotics design project.

## What Is Included

- `me5415_world`: Gazebo world, UR5e bringup launch files, table/gripper meshes, and food-object SDF models.
- `me5415_moveit_config`: MoveIt configuration, custom service definitions, and the main controller node.
- `src/me5415_moveit_config/src/robot_controller.py`: primary task controller with food-specific grasp policies.
- `../videos/`: recorded demonstrations for several food handling scenarios.

## Dependencies

This workspace targets ROS Noetic on Ubuntu 20.04.

Install the main ROS dependencies:

```bash
sudo apt update
sudo apt install ros-noetic-universal-robots
sudo apt install ros-noetic-moveit-commander
```

Clone these external packages into this workspace's `src/` folder:

```bash
cd ros_simulation/me5415_design_project/src
git clone git@github.com:JenniferBuehler/gazebo-pkgs.git
git clone git@github.com:JenniferBuehler/general-message-pkgs.git
git clone git@github.com:roboticsgroup/roboticsgroup_gazebo_plugins.git
```

Build the workspace:

```bash
cd ros_simulation/me5415_design_project
catkin_make
source devel/setup.bash
```

## Usage

Launch the Gazebo world:

```bash
roslaunch me5415_world world.launch
```

Gazebo starts paused so that the initial joint configuration can load reliably. Unpause Gazebo before continuing.

Launch MoveIt in a second terminal:

```bash
source devel/setup.bash
roslaunch me5415_world moveit.launch
```

Launch the controller in a third terminal:

```bash
source devel/setup.bash
roslaunch me5415_moveit_config robot_controller.launch
```

## Controller Interface

The controller exposes four main motion interfaces:

| Motion type | Input | Notes |
| --- | --- | --- |
| Move to saved joint | Saved joint name, currently `source_table` or `assemble_table` | Useful for repeatable staging poses. |
| Move via joint | Six joint angles | Direct joint-space command. |
| Move via Cartesian pose | `geometry_msgs/Pose` in the `world` frame | Uses IK, so singularities can occur. |
| Move in Cartesian direction | Axis and distance, for example `z + 0.10 m` | Useful for small approach, lift, and placement motions. |

Inspect robot joint states:

```bash
rostopic echo /eff_joint_traj_controller/state
```

Open or close the gripper:

```bash
# Close
rostopic pub /left_finger_joint_position_controller/command std_msgs/Float64 "data: 0.00"

# Open
rostopic pub /left_finger_joint_position_controller/command std_msgs/Float64 "data: 0.03"
```

## Food-Specific Grasp Policies

The main controller stores per-object policy parameters for gripper opening, pick/place descent, lift height, velocity scaling, acceleration scaling, transfer height, and required Cartesian planning fraction. These policies make it easier to tune the same robot program across foods with different shapes and handling sensitivities.

Supported policy keys currently include:

- `brocolli`
- `spaghetti`
- `meatball`
- `egg`
- `carrot`
- `sausage`
- `greenbean`
- `cookie`
- `juice`

## Troubleshooting

- If Gazebo cannot find food models, confirm that `me5415_world/models` is visible to Gazebo through the launch files or `GAZEBO_MODEL_PATH`.
- If MoveIt planning fails, reduce velocity/acceleration scaling or check the current Cartesian pose for singularities.
- If the robot starts in the wrong pose, restart Gazebo, wait for controllers to load, then unpause the simulation.
