# MPC fundamentals with MVRGO

Start with a one-dimensional double integrator, then use the same receding-horizon idea to balance the MVRGO quadruped on four feet. [docs/MPC_MATH.md](docs/MPC_MATH.md) explains the equations, state conventions, constraints, and solver used by each stage.

## Build

From the root of the learning workspace, in a fresh shell:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to mpc_fundamental --parallel-workers 24 \
  --symlink-install --cmake-args \
  -DPython3_EXECUTABLE=/usr/bin/python3 -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

If the OCS2 packages are already built in the sibling `ocs2_ros2_ws`, you can source `../ocs2_ros2_ws/install/setup.bash` and build only `mvrgo_description` and `mpc_fundamental` with `--packages-select`. Use `CMAKE_BUILD_PARALLEL_LEVEL=4` before `colcon build` to limit the C++ compiler jobs independently of the number of colcon package workers.

## Run the MVRGO standing example

```bash
ros2 run mpc_fundamental mvrgo_standing_mpc

MODEL="$(ros2 pkg prefix --share mvrgo_description)/urdf"
URDF="$MODEL/mvrgo_rl.urdf"
ros2 run mpc_fundamental mvrgo_standing_mpc "$URDF" /tmp/mvrgo_standing.csv
```

The example starts 3.5 cm below the nominal CoM height with a pitch error of 0.08 rad, then applies a forward shove at 1 s. It prints recovery and contact-force diagnostics over a four-second reduced-order simulation. The optional CSV records CoM error, attitude, velocities, and world-frame force for each foot on the same time row. The plant keeps all four contact points fixed and recomputes their moment arms as the CoM moves.

## Run the same MPC in MuJoCo

The optional `mvrgo_mujoco_mpc` executable closes the loop on the full linkage MJCF. It reads the simulated robot state, solves for desired foot forces, and sends torques to the twelve modeled motors. See [docs/MUJOCO.md](docs/MUJOCO.md) for build commands, headless and viewer modes, the torque conversion, and CSV fields. Pass `--walk` to run the forward crawl with scheduled contacts and swing-foot tracking.

## Run the lessons

All names in the table are executables under `ros2 run mpc_fundamental`, except the stage 03 launch file and the two plot scripts.

| Stage | Command or executable | What it teaches |
| --- | --- | --- |
| 01–02 | `cpp_basic`, `eigen_basics` | Equations of motion, matrix operations, quadratic cost |
| 03 | `ros2 launch mpc_fundamental 03.simple_control.launch.py` | A ROS 2 command → PD control → simulation loop |
| 04–05 | `dynamics_demo`, `state_space` | Continuous flow, Euler and exact discretization |
| 06–08 | `pid_controller`, `lqr_controller`, `optimal_control` | PD feedback, infinite-horizon LQR, finite-horizon Riccati recursion |
| 09 | `simple_mpc` | Receding horizon with a hard acceleration bound |
| 10–13 | `ocs2_dynamics_demo`, `ocs2_cost_demo`, `ocs2_constraint_demo`, `ocs2_ad_demo` | Dynamics Jacobians, cost derivatives, inequalities, automatic differentiation |
| 14–17 | `ocs2_mpc_demo`, `reference_demo`, `async_mpc_demo`, `pendulum_mpc` | SLQ, time-varying references, two-rate control, nonlinear pendulum |
| 18–19 | `pinocchio_demo "$URDF"`, `centroidal_demo "$URDF"` | Floating-base dimensions, CoM and centroidal dynamics |
| 20–21 | `gait_demo`, `swing_demo` | Contact schedules and smooth swing trajectories |
| 22 | `contact_demo`, `quadruped_mpc "$URDF" [baseline\|friction\|full]` | Contact inequalities and a single nonlinear OCS2 standing solve |
| 23–24 | `wbc_demo "$URDF"` | Whole-body inverse dynamics, an IMU/contact estimator, and OCS2 state conversion |
| 25 | `mvrgo_standing_mpc` | Closed-loop MVRGO standing with a linear centroidal prediction model and hard contact-force bounds |
| 26 | `mvrgo_mujoco_mpc` | MVRGO standing and forward crawl in the full MuJoCo linkage model |

Run each `quadruped_mpc` mode as a separate command. `baseline` uses only tracking costs, `friction` adds a soft friction pyramid, and `full` adds stance-foot velocity equalities. Automatic differentiation demos compile a shared library when they start and may take a few seconds.

```bash
ros2 run mpc_fundamental pinocchio_demo "$MODEL/mvrgo_description.urdf"

ros2 run mpc_fundamental pid_controller
ros2 run mpc_fundamental swing_demo
python3 src/mpc_fundamental/scripts/plot_pid.py
python3 src/mpc_fundamental/scripts/plot_swing.py
```

The plot scripts use NumPy and Matplotlib. The control lessons use `mvrgo_rl.urdf`, the twelve-joint reduced description. The CAD URDF includes the passive calf linkage and can be inspected with `pinocchio_demo`. The stage 25 standing exercise ends at desired contact forces. Stage 26 applies them through motor control in MuJoCo. The separate WBC lesson shows how a full rigid-body model can turn desired forces into joint torques.
