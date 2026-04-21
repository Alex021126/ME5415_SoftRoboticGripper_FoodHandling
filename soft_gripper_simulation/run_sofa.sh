#!/bin/zsh

set -euo pipefail

PROJECT_ROOT="$(cd "$(dirname "$0")" && pwd)"
WORKSPACE_ROOT="$(cd "$PROJECT_ROOT/.." && pwd)"

source "$WORKSPACE_ROOT/.sofa-py312/bin/activate"

export PYTHONHOME="/opt/homebrew/opt/python@3.12/Frameworks/Python.framework/Versions/3.12"
export PYTHONPATH="$WORKSPACE_ROOT/.sofa-py312/lib/python3.12/site-packages"
export DYLD_FRAMEWORK_PATH="/opt/homebrew/opt/python@3.12/Frameworks"
export SOFA_ROOT="$WORKSPACE_ROOT/SOFA_v25.12.00_MacOS"

"$SOFA_ROOT/bin/runSofa" \
  -l "$SOFA_ROOT/plugins/SofaPython3/lib/libSofaPython3.1.0.dylib" \
  -l "$SOFA_ROOT/plugins/SoftRobots/lib/libSoftRobots.1.0.dylib" \
  "$PROJECT_ROOT/scenes/gripper_scene.py"
