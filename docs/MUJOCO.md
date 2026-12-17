# MVRGO standing in MuJoCo

This lesson reuses the standing force optimizer from stage 25 and runs it against the supplied `mvrgo_description/mujoco/mvrgo_linkage.xml`. The MJCF includes the motor rotors, calf linkages, and physical contact geometry. MuJoCo integrates the robot at 1 kHz. The MPC updates desired contact forces at 25 Hz, and the joint controller updates motor commands at every physics step.

## Build and run

From the workspace root, point CMake to a MuJoCo C SDK containing `include/mujoco/mujoco.h` and `lib/libmujoco.so`. This workspace was verified with the local MuJoCo 4.1.0 SDK.

```bash
source /opt/ros/jazzy/setup.bash
# If using the prebuilt OCS2 packages in the sibling workspace:
source ../ocs2_ros2_ws/install/setup.bash

MUJOCO_SDK="$HOME/.mujoco/mujoco-4.1.0"
CMAKE_BUILD_PARALLEL_LEVEL=4 colcon build \
  --packages-select mvrgo_description mpc_fundamental \
  --parallel-workers 24 --symlink-install --cmake-args \
  -DPython3_EXECUTABLE=/usr/bin/python3 -DCMAKE_BUILD_TYPE=Release \
  -DMPC_WITH_MUJOCO=ON -DMPC_MUJOCO_ROOT="$MUJOCO_SDK"

source install/setup.bash
ros2 run mpc_fundamental mvrgo_mujoco_mpc --csv /tmp/mvrgo_mujoco.csv
ros2 run mpc_fundamental mvrgo_mujoco_mpc --gui --duration 20
```

When building OCS2 from source in this workspace, use `--packages-up-to mpc_fundamental` in place of `--packages-select mvrgo_description mpc_fundamental`. The MuJoCo target is opt-in. Headless mode runs without GLFW. For the viewer, have the GLFW development package available at build time and run from a graphical session. The tracking camera hides the CAD collision shells. Close the window or press Escape to exit.

```bash
ros2 run mpc_fundamental mvrgo_mujoco_mpc --no-push --duration 6
ros2 run mpc_fundamental mvrgo_mujoco_mpc --help
```

If using a MuJoCo Python wheel installed with `uv`, you can build the same C++ target from the wheel's headers and shared library. Resolve the wheel directory using that environment's Python.

```bash
MUJOCO_WHEEL="$(.venv-mujoco/bin/python -c 'import pathlib, mujoco; print(pathlib.Path(mujoco.__file__).parent)')"
MUJOCO_LIBRARY="$(find "$MUJOCO_WHEEL" -maxdepth 1 -type f -name 'libmujoco.so.*' -print -quit)"
```

In the build command, replace `-DMPC_MUJOCO_ROOT=...` with `-DMPC_MUJOCO_INCLUDE_DIR="$MUJOCO_WHEEL/include"` and `-DMPC_MUJOCO_LIBRARY="$MUJOCO_LIBRARY"`. Keep that SDK or wheel available at run time. Use `--cmake-clean-cache` if you change how the SDK is discovered after configuring.

## Walk forward

```bash
ros2 run mpc_fundamental mvrgo_mujoco_mpc --walk --duration 12 --csv /tmp/mvrgo_walk.csv
ros2 run mpc_fundamental mvrgo_mujoco_mpc --walk --gui --duration 20
```

The robot settles for one second, then ramps to a **0.10 m/s** forward reference over 0.60 s. The crawl lifts one leg at a time in the order RL → FL → RR → FR. Each leg gets a 0.28 s swing followed by 0.12 s with four feet scheduled in stance. Walking mode disables the standing test shove.

```mermaid
flowchart TD
    G["Crawl schedule and footholds"] --> P["Contact-force MPC"]
    G --> S["Swing-foot trajectory"]
    M["MuJoCo state and foot positions"] --> P
    M --> S
    P --> T["Stance and swing motor torques"]
    S --> T
    T --> M
```

For each horizon sample, the planner uses the scheduled stance feet and their predicted ground locations. The CoM and body dynamics are linearized about the moving reference $p_c^r$, with contact moment arms $r_i^r=p_i-p_c^r$. With $f_i^0$ the nominal vertical load on each stance foot and $\delta f_i=f_i-f_i^0$,

$$
\begin{aligned}
\dot v &= \frac{1}{m}\sum_{i\in\mathrm{stance}}\delta f_i,\\
I_0\dot\omega
&\approx
\sum_{i\in\mathrm{stance}}r_i^r\times (f_i^0+\delta f_i)
+\left(\sum_{i\in\mathrm{stance}} f_i^0\right)\times(p_c-p_c^r).
\end{aligned}
$$

The nominal forces sum to the robot's weight. Their moment about the moving reference can be nonzero when a foot lifts, so the predictor keeps that term. The MPC minimizes position, attitude, velocity, and force costs across the horizon. It projects every planned stance force onto the same friction cone as in the standing lesson and forces the scheduled swing leg's ground reaction to zero.

The swing leg follows the quintic trajectory from stage 21. Its tracking force is $F_{\mathrm{swing}}=K_p(p_d-p)+K_d(v_d-v)$, applied as a joint torque $J_i^\top F_{\mathrm{swing}}$. The controller uses a small downward touchdown target to help the pad settle during the contact transition. The MPC uses the ground surface for its contact prediction. The stance legs use the gravity and ground-reaction feedforward from the standing lesson, with lighter joint PD so the legs can move with the body.

The walking CSV adds the commanded forward position and speed, the scheduled swing foot, and measured foot-pad heights. The swing index is 0 for FL, 1 for FR, 2 for RL, 3 for RR, and −1 during four-foot stance. Desired contact force and measured vertical load are separate columns. The measured load can be nonzero near a scheduled switch as the foot physically lifts off or touches down.

## Trace the control loop

```mermaid
flowchart TD
    M["MuJoCo state and joints"] --> O["CoM, attitude and velocity"]
    O --> P["Standing MPC at 25 Hz"]
    P --> T["Force to motor torque at 1 kHz"]
    M --> T
    T --> A["Twelve motor commands"]
    A --> M
    M --> C["Measured foot contact loads"]
```

1. **Reset the pose.** Set the 12 output joints to the MVRGO nominal stance. For each leg, initialize the crank, rod, and rotor from the calf angle. Shift the base so the lowest spherical foot pad touches the ground plane.
2. **Get the state.** Read the MuJoCo subtree CoM and compute its world velocity as $J_{p_c}(q)v$. Read world-aligned angular velocity from the base rotational Jacobian. The resulting state $[\delta p_c,\mathrm{roll},\mathrm{pitch},\mathrm{yaw},\dot p_c,\omega]$ goes directly into the stage 25 optimizer.
3. **Choose reaction forces.** Build the frozen nominal model from the MJCF masses, foot pad contact locations, and the inertia of the complete robot about its CoM. The 0.60 s horizon and the hard friction constraints are the same as in [MPC_MATH.md](MPC_MATH.md#25-mvrgo-standing-mpc).
4. **Drive the motors.** Recompute the foot Jacobians at the bottom of each pad and the MuJoCo bias force at each physics step. Convert the planned reaction forces into motor commands using the equations below.
5. **Measure the response.** MuJoCo resolves actual ground contacts, the four-bar closures, and the gear constraints. The CSV has desired XYZ forces per foot and measured vertical pad-to-ground loads in world coordinates, ordered FL, FR, RL, RR. Effort limits, contact compliance and plant motion can make the measured loads differ from the requested ones.

## From planned foot force to torque

Let $h(q,v)$ be MuJoCo's generalized bias force, $J_i$ the world-frame linear Jacobian at the spherical pad contact point, and $f_i^*$ the force the MPC wants the ground to exert on the robot. A teaching approximation to inverse dynamics is to balance the bias and the desired contact wrench.

$$
\tau_{\rm gen}^{\rm ff}=h(q,v)-\sum_i J_i(q)^\top f_i^*.
$$

Only joint components become motor commands. The base wrench in this equation is carried by the planned foot forces and the actual ground contacts. Each joint also gets a posture term $K_p(q_0-q)-K_d\dot q$, with $K_p=65$ and $K_d=4$ in the demo. The controller clips the combined output-side torque using the reduced URDF effort limits (60 N·m for the hip and thigh and 40 N·m for the calf), then respects the MJCF motor control range.

The calf motor drives the **rotor**, and the gear and four-bar relations give

$$
q_{\rm crank}=q_{\rm calf},\qquad
q_{\rm rod}=-q_{\rm calf},\qquad
q_{\rm rotor}=-\tfrac{13}{9}q_{\rm calf}.
$$

Virtual work $\tau_a\,\delta q_a=\tau_b\,\delta q_b$ maps along these coordinates. Project the full generalized force onto independent calf motion and then convert the resulting output-side command back to the rotor.

$$
\begin{aligned}
\tau_{\rm calf}^{\rm ff}
 &= \tau_{\rm gen,calf}^{\rm ff}+\tau_{\rm gen,crank}^{\rm ff}
    -\tau_{\rm gen,rod}^{\rm ff}-\tfrac{13}{9}\tau_{\rm gen,rotor}^{\rm ff},\\
\tau_{\rm rotor}^{\rm cmd}
 &=\frac{\tau_{\rm calf}^{\rm cmd}}{-13/9}.
\end{aligned}
$$

The code accounts for each motor's MJCF gear gain when writing `data.ctrl`. During the optional test shove, it applies 80 N in world $+x$ to the base for 50 ms starting at 1 s, an impulse of 4 N·s. The controller itself only actuates the motors.

The default run is a four-foot standing exercise on level ground. Use `--walk` for the level-ground crawl. Its state comes from simulator ground truth. It uses joint PD and Jacobian-transpose feedforward at the motor layer, while the separate WBC lesson shows a constrained inverse-dynamics solve.
