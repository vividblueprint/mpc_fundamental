# From a double integrator to MVRGO standing MPC

Read stages 04–09 for the core MPC idea, then jump to [stage 25](#25-mvrgo-standing-mpc). Stages 10–24 explain how the same ideas extend to OCS2, contact scheduling, whole-body dynamics, and state estimation. Run commands are in [README.md](../README.md).

## 01–05. Dynamics and discretization

A **state** stores what the model needs to predict the next instant. An **input** is an independent command. Stage 01 compares the scalar systems `dx/dt = u` and `dx/dt = −x + u`. The step function uses forward Euler, $x_{k+1}=x_k+\Delta t\,f(x_k,u_k)$.

The double integrator in stages 02–05 uses position $p$, velocity $v$ and commanded acceleration $u$.

$$
x=\begin{bmatrix}p\\v\end{bmatrix},\qquad
\dot x=A_cx+B_cu,\qquad
A_c=\begin{bmatrix}0&1\\0&0\end{bmatrix},\quad
B_c=\begin{bmatrix}0\\1\end{bmatrix}.
$$

With constant $u$ over one sample, $v$ is linear in time and $p$ is quadratic. Stages 05–09 use the exact sample matrices wherever they include the $\tfrac12\Delta t^2$ term.

$$
x_{k+1}=A_dx_k+B_du_k,\qquad
A_d=\begin{bmatrix}1&\Delta t\\0&1\end{bmatrix},\quad
B_d=\begin{bmatrix}\tfrac12\Delta t^2\\\Delta t\end{bmatrix}.
$$

For $p=v=0$, $u=1$ and $\Delta t=0.1$ s, exact integration gives $p^+=0.005$ m and $v^+=0.1$ m/s. Euler gives $p^+=0$ and the same velocity. Stage 02 also rotates world gravity into the base frame. If $R$ maps base vectors to world coordinates, $g_b=R^\top g_w$. Its example uses a unit gravity vector.

## 03 and 06. PD feedback

The executable named `pid_controller` and the ROS controller use **PD feedback**, with $K_p=2$, $K_d=3$, and a stationary reference $p_r=5$ m.

$$
u=K_p(p_r-p)-K_dv,\qquad
\dot e=(A_c-B_cK)e,\qquad K=[K_p\quad K_d].
$$

The continuous closed-loop poles are $-1$ and $-2$. The ROS example sends the target on `/target_position`, estimates the input from `/robot_state`, and publishes it on `/control_input`. Its simulated plant uses Euler at a nominal 10 ms period. Stage 06 writes the state and input sampled at each CSV timestamp before applying the next update.

## 07–09. LQR, finite optimal control, and constrained MPC

For the stationary target, $e=x-x_r$ follows $e_{k+1}=A_de_k+B_du_k$. A running cost $e^\top Qe+u^\top Ru$ trades tracking against effort. In the double-integrator lessons $Q=\operatorname{diag}(10,1)$ and $R=0.1$. Stage 07 iterates the discrete Riccati equation until $P$ converges, then applies one constant feedback gain. Stage 08 starts from $P_N=Q_f$ and computes a time-dependent gain over one finite horizon.

$$
\begin{aligned}
K_k &=(R+B_d^\top P_{k+1}B_d)^{-1}B_d^\top P_{k+1}A_d,\\
P_k &=Q+A_d^\top P_{k+1}A_d
       -A_d^\top P_{k+1}B_dK_k,\qquad u_k=-K_ke_k.
\end{aligned}
$$

Stage 09 solves again at each step with $-3\le u_k\le3$. Stack $x_1,\dots,x_N$ and $u_0,\dots,u_{N-1}$ as $X$ and $U$.

$$
X=S_xx_0+S_uU,\qquad
(S_x)_i=A_d^i,\qquad
(S_u)_{ij}=
\begin{cases}A_d^{i-j-1}B_d,&j<i,\\0,&j\ge i.\end{cases}
\quad i=1,\ldots,N,\quad j=0,\ldots,N-1.
$$

The cost uses a block diagonal $\bar Q=\operatorname{diag}(Q,\ldots,Q,Q_f)$ and stacked reference $X_r$. Expanding $\|X-X_r\|_{\bar Q}^2+\|U\|_{\bar R}^2$ gives gradient $HU+b$, where $H=2(S_u^\top\bar Q S_u+\bar R)$ and $b=2S_u^\top\bar Q(S_xx_0-X_r)$. One projected-gradient step is $U^+=\operatorname{clip}(U-\alpha(HU+b),-3,3)$ with $\alpha=1/\lambda_{\max}(H)$. Apply only $u_0$, shift the plan forward, read the new state, and solve again.

## 10–17. The same problem in OCS2

| Stages | Formula | What to read in the code |
| --- | --- | --- |
| 10 | $f=[v,u]^\top$, $f_x=A_c$, $f_u=B_c$ | Dynamics value and Jacobians |
| 11 | $\ell=\tfrac12e_x^\top Qe_x+\tfrac12e_u^\top Re_u$ | Gradients $Qe_x$, $Re_u$ and Hessians $Q$, $R$. The mixed Hessian is zero. |
| 12 | $h(u)=[u_{\max}-u, u_{\max}+u]^\top\ge0$ | $h_x=0$, $h_u=[-1,1]^\top$ |
| 13 | $\dot\theta=\omega$, $\dot\omega=-9.81\sin\theta+u$ | CppAD generates the Jacobians. $\partial\dot\omega/\partial\theta=-9.81\cos\theta$. |
| 14–16 | Stationary $x_r=[p_r,0]^\top$ or moving $x_r(t)=[p_0+v_r(t-t_0),v_r]^\top$ | Target trajectories, SLQ optimizer and latest-policy exchange |
| 17 | $\dot\omega=-9.81\sin\theta-0.2\omega+u$ in the plant | Upright target $\theta_r=\pi$, RK4 simulation, actuator clipping and a velocity disturbance |

The OCS2 problem in stage 14 minimizes the continuous-time tracking objective $\phi(x(T))+\int_t^T [\ell(x,u)+\sum_i b(h_i)]\,ds$. The relaxed barrier $b(h)$ is $-\mu\log h$ for $h>\delta$ and a quadratic continuation for $h\le\delta$. It lets the optimizer evaluate violations and penalize them. The acceleration bounds in stages 14 and 16 are soft, so a large reference jump can temporarily produce $|u|>3$.

SLQ integrates the current candidate forward, linearizes the dynamics and approximates the cost locally, and solves the resulting time-varying LQ problem backward. A line search tests the update with another rollout. The policy contains a nominal input and feedback around the nominal state, $u(t,x)=u^*(t)+K(t)[x-x^*(t)]$ using the signed policy gain. Stage 16 runs the MPC solver at about 20 Hz and evaluates the latest policy at about 200 Hz.

For stage 17, with $f(x,u)$ the plant flow and the input fixed during the step, RK4 uses $k_1=f(x,u)$, $k_2=f(x+\Delta t k_1/2,u)$, $k_3=f(x+\Delta t k_2/2,u)$ and $k_4=f(x+\Delta t k_3,u)$. The step is $x^+=x+\Delta t(k_1+2k_2+2k_3+k_4)/6$. The demo clips $u$ to $[-10,10]$ before applying it.

## 18–19. From URDF to centroidal dynamics

Pinocchio reads joint axes, link transforms, masses, inertial origins, and inertia tensors from the URDF. Forward kinematics places the four foot frames in the world. If body $i$ has mass $m_i$ and world CoM $p_i$, the robot CoM is the mass-weighted mean.

$$
m=\sum_i m_i,\qquad p_c=\frac{\sum_i m_i p_i}{m}.
$$

| Representation | Configuration and velocity dimensions | Used by |
| --- | --- | --- |
| Quaternion free-flyer and 12 joints | $n_q=7+12=19$, $n_v=6+12=18$ | Pinocchio reduced URDF, WBC, state estimator, standing example model extraction |
| OCS2 Euler-coordinate floating base and 12 joints | $n_q=n_v=6+12=18$ | Centroidal dynamics and OCS2 quadruped MPC |
| CAD tree with 24 movable joint entries | $n_q=31$, $n_v=30$ | Stage 18 checks the full model and applies the twelve mimic position relations to the displayed pose |

For the CAD tree the snapshot satisfies $q_{\mathrm{mimic}}=a\,q_{\mathrm{source}}+b$. The reported CAD tree dimensions are storage sizes before eliminating these dependent coordinates. The control model uses the reduced URDF. In both URDFs the thigh and calf joints have nonzero origin rotations, so read the MVRGO angles in URDF coordinates. The reduced nominal stance uses hip $0$, thigh $-0.15$ rad and calf $0.52$ rad on every leg. The base is translated vertically to put the nominal foot-frame origins on the support plane used in the demos.

Linear momentum $\ell$ equals mass times CoM velocity. Angular momentum $k$ here is taken about the CoM. The feet exert ground reaction forces $f_i$ in world XYZ and $r_i=p_{\mathrm{foot},i}-p_c$ is the lever arm.

$$
\ell=m\dot p_c,\qquad
\dot\ell=\sum_i f_i+mg_w,\qquad
\dot k=\sum_i r_i\times f_i,\qquad
g_w=[0,0,-9.81]^\top.
$$

Uniform gravity acts through the CoM, giving zero moment about it. For a moving robot, Pinocchio's centroidal momentum matrix maps generalized velocity to total momentum.

$$
\begin{bmatrix}\ell\\k\end{bmatrix}
       =A_g(q)v
       =A_b(q)v_b+A_j(q)\dot q_j.
$$

OCS2 stores $\bar h=[\ell;k]/m$. Its 24-state vector is $[\bar h,p_b,\mathrm{yaw},\mathrm{pitch},\mathrm{roll},q_j]$. The 24-input vector is $[f_{\mathrm{FL}},f_{\mathrm{FR}},f_{\mathrm{RL}},f_{\mathrm{RR}},\dot q_j]$. Given the input joint rates, the base rates come from solving $A_bv_b=m\bar h-A_j\dot q_j$. Stage 19 uses the single rigid body variant with nominal CoM offset and inertia. Its demonstration of equal vertical loads balances gravity. With a displaced CoM, equal loads can still produce a net roll or pitch moment.

## 20–22. Gait, swing, and contacts

**Gait scheduler.** Mode $=8c_{\mathrm{FL}}+4c_{\mathrm{FR}}+2c_{\mathrm{RL}}+c_{\mathrm{RR}}$ with each $c_i$ equal to 1 for stance. Standing is 15. A trot alternates 9 (FL and RR) and 6 (FR and RL).

**Swing trajectory.** For $s=\operatorname{clip}(t/T,0,1)$, the quintic blend is $b(s)=10s^3-15s^4+6s^5$. Swing height uses $c(s)=64s^3(1-s)^3$, which peaks at 1 at mid-swing. If $p_0$ and $p_1$ are the lift-off and touchdown positions, then

$$
p(s)=p_0+b(s)(p_1-p_0)+h,c(s)e_z.
$$

Apply the chain rule with $ds/dt=1/T$ during swing. Velocity scales with $1/T$ and acceleration with $1/T^2$. Both derivatives vanish at the endpoints.

**Contact constraints.** The stage 22 friction pyramid is $f_z\ge0$ and $|f_x|+|f_y|\le\mu f_z$. The solver encodes the absolute values as four linear inequalities, $\mu f_z\pm f_x\pm f_y\ge0$. A swing foot has $f_i=0$. The contact demo switches FL from stance to swing and shows how a leftover stance force violates the swing equality. The all-stance `full` diagnostic also imposes $J_i(q)v=0$ on the linear part of each foot Jacobian. Its friction terms are soft. The diagnostic computes one policy at the initial observation. Mode 15 stays active on the entire horizon.

## 23–24. Whole-body control and estimation

The WBC demo uses the full rigid-body equation with $v$ the generalized velocity and $a=\dot v$.

$$
M(q)a+h(q,v)=S^\top\tau+J_c^\top f,\qquad
S=[0_{12\times6}\quad I_{12}],\qquad
J_i a+\dot J_i v=0\quad(i\text{ in stance}).
$$

$M$ is the mass matrix, $h$ collects gravity and velocity terms, $S^\top$ inserts joint torques after the six floating-base rows, and $J_c^\top f$ maps foot forces into generalized forces by virtual work. In swing the code sets the corresponding force to zero. With $z=[a,f,\tau]$, these equalities become $Ez=b$. The demo tracks desired joint acceleration and desired forces by minimizing $\tfrac12(z-z_r)^\top H(z-z_r)$. It solves the equality-constrained optimum and checks $\|Ez-b\|$.

$$
\begin{bmatrix}H&E^\top\\E&0\end{bmatrix}
\begin{bmatrix}z\\\lambda\end{bmatrix}
=\begin{bmatrix}Hz_r\\b\end{bmatrix}.
$$

The IMU measures specific force $a_{\rm imu}$ in body coordinates. The estimator uses the measured orientation $R$ and computes $a_w=Ra_{\rm imu}+g_w$. For each stationary stance foot, a second velocity estimate is the negative of the foot velocity produced by body rotation and joint motion with base translation set to zero. The code averages these estimates and blends them with the IMU prediction.

$$
v_{\rm pred}=v+\Delta t\,a_w,\quad
\alpha=1-e^{-\Delta t/0.05},\quad
v^+=(1-\alpha)v_{\rm pred}+\alpha v_{\rm kin},\quad
p^+=p+\Delta t\,v^+.
$$

During flight the estimator uses $v_{\rm pred}$. The static WBC demo converts the estimate into an OCS2 state, including the normalized momentum. The WBC equality solve itself has no torque box or friction inequalities.

## 25. MVRGO standing MPC

```mermaid
flowchart TD
    U["MVRGO URDF"] --> G["Nominal mass, inertia, CoM and feet"]
    G --> P["Linear horizon prediction"]
    G --> S["Reduced-order plant"]
    X["Current CoM, attitude and velocities"] --> P
    P --> Q["Minimize tracking and force cost"]
    C["Four friction cones and normal-force bounds"] --> Q
    Q --> F["First four foot forces"]
    F --> S
    S --> X
```

This demo plans world-frame ground reaction forces for all four feet at 25 Hz over 15 samples (0.60 s). The twelve states are $x=[\delta p_c,\eta,v,\omega]$, where $\eta=[\mathrm{roll},\mathrm{pitch},\mathrm{yaw}]$ is a small-angle deviation about the level nominal attitude. The input is the twelve components of the four foot forces. The robot model provides $m$, the nominal centroidal inertia $I_0$, the nominal CoM $p_{c0}$, and nominal lever arms $r_{i0}$.

### Standing equilibrium

The ground must supply the robot's weight and balance all moment about its CoM. With only vertical nominal forces $f_{i0}=[0,0,n_i]^\top$, solve for the minimum-norm vertical loads $n$ subject to

$$
\begin{bmatrix}
1&1&1&1\\
r_{\mathrm{FL},y}&r_{\mathrm{FR},y}&r_{\mathrm{RL},y}&r_{\mathrm{RR},y}\\
-r_{\mathrm{FL},x}&-r_{\mathrm{FR},x}&-r_{\mathrm{RL},x}&-r_{\mathrm{RR},x}
\end{bmatrix}
n=\begin{bmatrix}mg\\0\\0\end{bmatrix}.
$$

The reference uses these generally unequal loads. The optimizer chooses deviations $\delta f_i=f_i-f_{i0}$.

### Linearize the moment about the nominal stance

With stationary feet, the exact moment about the instantaneous CoM includes the moving lever arm. Expand the cross product.

$$
(r_{i0}-\delta p_c)\times(f_{i0}+\delta f_i)
 =r_{i0}\times f_{i0}+r_{i0}\timesdelta f_i
   -\delta p_c\times f_{i0}-\delta p_c\timesdelta f_i.
$$

The nominal terms sum to zero. Drop the product of two deviations for a first-order model. With constant world-frame inertia and small angles the predictor becomes

$$
\dot{\delta p_c}=v,\qquad \dot\eta\approx\omega,\qquad
\dot v=\frac{1}{m}\sum_i\delta f_i,\qquad
\dot\omega=I_0^{-1}\!\left(\sum_i r_{i0}\times\delta f_i+[0,0,mg]^\top\times\delta p_c\right).
$$

For example, a forward CoM displacement changes the pitch moment of the nominal vertical loads. Including this term lets the optimizer compensate even when the velocity is close to zero. The plant recomputes the full lever arm at each sample and holds the current acceleration for the step, so it retains the force–position product omitted from prediction.

Write $\dot x=A_c x+B_c\delta f$. For this block structure $A_c^4=0$. With $D=\Delta t A_c$, the zero-order-hold sample matrices are finite polynomials.

$$
A_d=I+D+D^2/2+D^3/6,\qquad
B_d=\Delta t(I+D/2+D^2/6+D^3/24)B_c.
$$

### Form and solve the horizon problem

Use the stacked prediction from stage 09 with force deviations $\Delta F$ in place of $U$. The target error state is zero. Minimize

$$
J=\tfrac12 X^\top\bar Q X+\tfrac12\Delta F^\top\bar R\Delta F,\qquad
H=S_u^\top\bar Q S_u+\bar R,\qquad
b=S_u^\top\bar Q S_xx_0.
$$

Stage 25 uses $Q=\operatorname{diag}(180,180,250,65,65,40,20,20,25,4,4,3)$, terminal weight $4Q$, and $R=0.004 I_{12}$. $R$ penalizes changes from the equilibrium force. Each *actual* foot force must obey

$$
0\le f_z\le mg,\qquad \sqrt{f_x^2+f_y^2}\le 0.6 f_z.
$$

The feasible set is a circular friction cone truncated by the normal-force limit. For a trial force with tangential length $t$ and vertical coordinate $z$, the projection preserves the tangential direction. At any candidate height $z'$, the closest tangential length is $\min(t,\mu z')$. Minimizing $(z'-z)^2+[\max(0,t-\mu z')]^2$ gives the unconstrained height $z$ inside the cone, or $(z+\mu t)/(1+\mu^2)$ otherwise. Clip the height to $[0,mg]$ and scale the horizontal components to fit the disk at the clipped height.

In code, take a gradient step of size $1/\lambda_{\max}(H)$, add the nominal forces, project each foot independently and subtract the nominal forces again. An extrapolated iterate accelerates the next gradient step. The control loop applies the first **projected** force vector and shifts the plan to warm-start the next solve. The CSV stores actual forces in newtons and the CoM error in meters relative to the nominal stance.

The exercise models balance on flat ground with small attitude deviations, fixed contact points and constant nominal inertia. It validates the contact-force calculation and recovery in a reduced-order plant. Stage 26 closes this controller around the full robot in MuJoCo. [MUJOCO.md](MUJOCO.md) derives the joint torque and rotor transmission equations and shows how to compare planned and measured contact loads.
