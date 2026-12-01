# cell_planning_curobo: installation

Nothing here is installed by the build. The cuRobo backend runs in its own
Python environment with PyTorch and CUDA; the ROS node re-execs into that
interpreter at start (`venv.py`) and appends the system `dist-packages` so
rclpy and the message packages stay importable.

## 1. Environment

cuRobo `v0.7.8` is pinned (tag, not branch). It needs a CUDA toolkit that
matches the PyTorch build, and `ninja` for the extension build.

As built on this machine 2026-11-30 (Ubuntu 24.04, RTX A4500, driver 580, CUDA toolkit
12.8 from NVIDIA's apt repo: `sudo apt install cuda-toolkit-12-8`):

```bash
export CUDA_HOME=/usr/local/cuda-12.8 PATH=/usr/local/cuda-12.8/bin:$PATH TORCH_CUDA_ARCH_LIST=8.6 MAX_JOBS=8
python3 -m venv ~/.venvs/curobo            # system Python 3.12 (same as ROS Jazzy)
. ~/.venvs/curobo/bin/activate
pip install --upgrade pip wheel ninja setuptools
pip install torch==2.9.1 --index-url https://download.pytorch.org/whl/cu128
git clone --branch v0.7.8 --depth 1 https://github.com/NVlabs/curobo.git ~/src/curobo
pip install pyyaml numpy
pip install -e ~/src/curobo --no-build-isolation     # builds the CUDA kernels (minutes)
pip install warp-lang==1.11.1    # cuRobo 0.7.8 uses warp.torch, removed in later warp releases
deactivate
```

Offline check (no ROS, no cell): `~/.venvs/curobo/bin/python ros2_ws/src/cell_planning_curobo/tools/offline_check.py`
builds the robot model and plans home -> pre-grasp -> home around a box.

Check:

```bash
~/.venvs/curobo/bin/python -c "import torch, curobo; print(torch.__version__, torch.cuda.is_available(), curobo.__version__)"
```

`torch.cuda.is_available()` must print `True`; the backend refuses to start
otherwise.

## 2. Tell the cell where the interpreter is

In `config/cell.yaml`:

```yaml
planner:
  backend: curobo
  curobo:
    python: ~/.venvs/curobo/bin/python
```

or export `CELL_CUROBO_PYTHON=~/.venvs/curobo/bin/python`.

## 3. Robot description

- Arm collision spheres come from `config/robot/ur5e.xrdf` (34 spheres over
  `base_link` through `tcp`), converted at start with cuRobo's
  `convert_xrdf_to_curobo`.
- RG2 spheres: `config/robot/rg2_collision_spheres.yaml`, fitted from the RG2
  collision meshes by `ros2_ws/.venv/bin/python tools/fit_rg2_spheres.py`
  (2026-11-30: 122 spheres, every surface sample covered, 1 mm margin). The
  backend refuses to start while any RG2 link has no spheres.
- The URDF is `ros2_ws/src/robot_description/urdf/ur5e_ros.urdf`. Meshes are
  not loaded (collision is sphere-based), so `package://` URIs are fine.

## 4. Run

Set `planner.backend: curobo`, then bring the cell up as usual; the bringup
includes `cell_planning_service/launch/planning_service.launch.py`, which
starts `curobo_planning_node` instead of the MoveIt node. move_group still
runs, because `sync_collision_objects` reads MoveIt's planning scene back to
mirror synced registry objects (see `curobo_backend.py`).

Standalone:

```bash
source /opt/ros/jazzy/setup.bash && source ros2_ws/install/setup.bash
ros2 run cell_planning_curobo curobo_planning_node
```

## 5. Depth obstacles (experimental, off by default)

`planner.depth_obstacles: true` turns on `depth_obstacles.py`: the scene
camera's depth image is back-projected through TF into a voxel grid over a
fixed box and handed to cuRobo as a `VoxelGrid` obstacle. Every parameter
under `planner.curobo.depth` is a `TODO(mohammad)`; the layer refuses to
start while they are zero. Known limitations are in the module docstring:
no temporal filtering, the robot is masked crudely, and the voxel feature
convention must be validated against v0.7.8 before plans that depend on it
are trusted. MoveIt's point-cloud path failed in this cell before and
cuRobo's nvblox examples have known issues, which is why this stays behind a
flag.

## 6. Comparing backends

Every service response carries `report.backend`, `report.planning_time_s`
and `report.failure_code`. The episode record (Milestone 6) logs them, so
MoveIt and cuRobo runs can be compared on the same requests.
