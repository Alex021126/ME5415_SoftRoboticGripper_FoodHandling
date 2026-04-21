# SOFA Environment

This file documents the local environment used to run the SOFA soft-gripper scene. The paths are intentionally explicit so another user can adapt the runner script to their own installation.

## Required Local Resources

- SOFA distribution: `../SOFA_v25.12.00_MacOS`
- Python virtual environment: `../.sofa-py312`
- Homebrew Python 3.12 framework:
  - `/opt/homebrew/opt/python@3.12/Frameworks/Python.framework/Versions/3.12`
  - `/opt/homebrew/opt/python@3.12/Frameworks`

## SOFA Plugins

The scene uses:

- `SofaPython3`
- `SoftRobots`
- `MultiThreading`
- Core SOFA components loaded inside `scenes/gripper_scene.py` through `RequiredPlugin`

## Launch Environment Variables

`run_sofa.sh` sets:

- `PYTHONHOME`
- `PYTHONPATH`
- `DYLD_FRAMEWORK_PATH`
- `SOFA_ROOT`

## Expected Directory Layout

The provided script expects these sibling directories one level above `soft_gripper_simulation/`:

```text
.
|-- .sofa-py312/
|-- SOFA_v25.12.00_MacOS/
`-- soft_gripper_simulation/
```

If these paths change, update `run_sofa.sh` or export equivalent environment variables before launching.
