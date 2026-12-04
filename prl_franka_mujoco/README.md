# prl_franka_mujoco

MuJoCo simulation of the PRL Franka using [mujoco_ros2_control](https://github.com/ros-controls/mujoco_ros2_control).

```bash
ros2 launch prl_franka_run franka.launch.py use_mujoco:=true [mujoco_headless:=true] [use_moveit:=true]
```

The MJCF scene is generated at launch from the prl_franka URDF (xacro arg `mujoco:=true`).
MuJoCo compiles the URDF, then the `<mujoco_extras>` block from `urdf/prl_franka_mujoco.xacro` is applied
on top: joint armature (from Franka's `dynamics.yaml`), gravity compensation, torque actuators,
finger coupling and simulation options.

## Files

- `urdf/prl_franka_mujoco.xacro`: `ros2_control` block and `<mujoco_extras>`
- `launch/sim_mujoco.launch.py`: URDF to MJCF conversion, `ros2_control_node`, controller spawners
- `config/arm_controllers_mujoco.yaml`: overrides for `prl_franka_control/config/arm/arm_controllers.yaml`

## Meshes

MuJoCo only reads STL/OBJ. Each `.dae` visual is split into one OBJ per material with `python3-pyassimp`
and cached in `$ROS_HOME/prl_franka_mujoco/meshes/`. Collision geoms are in group 3 (hidden in the viewer).

## Limitations

- No Franka `robot_model` interface: `torque_passthrough_controller` runs with `gravity_source: none`.
- Fixed cameras and the F/T sensor are not simulated.
