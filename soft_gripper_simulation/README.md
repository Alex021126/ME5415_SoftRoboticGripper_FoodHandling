# SOFA Soft-Gripper Simulation

This folder contains the SOFA simulation package for the TPU soft gripper. The scene models two deformable gripper fingers, cable-driven actuation, contact, and direct grasping behavior around test objects.

## Contents

- `scenes/gripper_scene.py`: main SOFA Python scene.
- `meshes/`: repaired STL surfaces and ASCII volumetric meshes for the gripper fingers.
- `scripts/repair_finger_meshes.py`: helper for mesh preparation.
- `results/`: screenshots and recordings from successful simulation runs.
- `run_sofa.sh`: local launch script.
- `ENVIRONMENT.md`: SOFA, Python, plugin, and path notes.

## Run

From this folder:

```bash
./run_sofa.sh
```

If needed, make it executable first:

```bash
chmod +x ./run_sofa.sh
./run_sofa.sh
```

The launch script was written for the macOS SOFA environment used during development. Update the paths in `run_sofa.sh` if your SOFA distribution, Python framework, or virtual environment is installed elsewhere.

## Scene Behavior

The main scene:

- Loads the left and right finger volumetric meshes.
- Adds collision and visual models for each finger.
- Places the gripper around a target object.
- Drives both fingers through cable displacement.
- Records grasp progression through the `GripperClosingController` logic.

Important parameters such as stiffness, density, friction, cable increment, maximum cable displacement, and target-object dimensions are declared near the top of `scenes/gripper_scene.py`.

## Results

Example outputs are kept in `results/`:

- `Grab an egg.png`
- `Grab an egg.mov`
- `Grab a ball.png`

These are included so the project can be reviewed without recreating the SOFA runtime.
