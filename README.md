# Nonlinear Robust Controller — TurtleBot3 Burger

**Trajectory tracking using Lyapunov kinematic control and regularized dynamic control, with an identified velocity interface.**

Experimental project in **C++17 / ROS 2 Humble**, running on a real TurtleBot3 Burger. The package is named `nonlinear_robust_controller`. Executables and services retain the `burger_` prefix.

The robot follows a circle or a figure-eight, with gradual start-up and stopping. The program can inject command disturbances, visualize trajectories, and record errors as well as computation times.

> **Scientific scope.** The controller is inspired by Zidani et al. [1], particularly the combination of Lyapunov control and sliding-mode control at the dynamic level. On this robot, the available control input is a velocity command. The dynamic loop generates a desired acceleration, which is converted into a velocity command using an identified model. Motor torques are neither directly commanded nor measured. The ideal proofs below do not constitute a proof of global stability for the real implementation.

## Table of Contents

1. [Objectives and scientific reference](#1-objectives-and-scientific-reference)
2. [Notation and kinematic model](#2-notation-and-kinematic-model)
3. [Control-loop diagram](#3-control-loop-diagram)
4. [Errors and kinematic control](#4-errors-and-kinematic-control)
5. [Lyapunov analysis and convergence](#5-lyapunov-analysis-and-convergence)
6. [Regularized dynamic control](#6-regularized-dynamic-control)
7. [Identification and velocity interface](#7-identification-and-velocity-interface)
8. [Reference trajectories](#8-reference-trajectories)
9. [Disturbances and robustness](#9-disturbances-and-robustness)
10. [Architecture and measurements](#10-architecture-and-measurements)
11. [Configuration](#11-configuration)
12. [Build and launch](#12-build-and-launch)
13. [Visualization and analysis](#13-visualization-and-analysis)
14. [Experimental results](#14-experimental-results)
15. [Limitations and further validation](#15-limitations-and-further-validation)
16. [References](#16-references)

## 1. Objectives and scientific reference

The objective is to track a **trajectory parameterized over time**, not merely to reach a geometric curve. Therefore, reaching the correct position with a delay still constitutes a tracking error.

The reference paper [1] presents a kinematic/dynamic cascade, with a dynamic controller using Lyapunov theory and sliding-mode control. It considers torque control and presents simulation results. This project uses its structure as a starting point, with the following adaptations:

| Element | Project choice |
|---|---|
| Pose error | Expressed in the robot frame |
| Outer loop | Generates target velocities from pose errors |
| Inner loop | Generates desired accelerations from target-velocity errors |
| Robust term | Continuous saturation with a boundary layer |
| Action on the robot | Velocity commands sent to the existing driver |
| Actuation model | Two empirical first-order models with delay |
| Validation | Odometry tracking, gyroscope, log integrity, and timing |

The equations and proofs in this README use the conventions of the code. Their numbering does not match that of the paper. No convergence result from the paper is automatically transferred to the Burger.

## 2. Notation and kinematic model

### 2.1 Frames and quantities

We consider a flat ground surface and the point $P$ located at the midpoint of the drive axle. In the ideal model, the wheels roll without lateral slipping.

| Symbol | Definition | Unit |
|---|---|---|
| $q=(x,y,\theta)^\mathsf T$ | Pose of $P$ in the fixed frame | m, m, rad |
| $q_r=(x_r,y_r,\theta_r)^\mathsf T$ | Reference pose | m, m, rad |
| $\nu=(v,\omega)^\mathsf T$ | Longitudinal and angular velocities | m/s, rad/s |
| $\nu_r=(v_r,\omega_r)^\mathsf T$ | Reference velocities | m/s, rad/s |
| $\nu_c$ | Velocities requested by the kinematic loop | m/s, rad/s |
| $\varepsilon=\nu-\nu_c$ | Ideal dynamic error | m/s, rad/s |
| $a^*$ | Accelerations requested by the dynamic loop | m/s², rad/s² |
| $z$ | Integrated state of the interface | m/s, rad/s |
| $u=(u_v,u_\omega)^\mathsf T$ | Commands sent to the velocity chain | m/s, rad/s |

During operation, the pose comes from odometry; the velocity feedback consists of filtered longitudinal odometry velocity and filtered gyroscope measurements. These estimates are not an independent measurement of the robot's ground displacement.

### 2.2 Nonholonomic constraint

In an orthonormal fixed basis, the robot's forward and left directions are:

$$
\mathbf u=\begin{bmatrix}\cos\theta\\\sin\theta\end{bmatrix},
\qquad
\mathbf n=\begin{bmatrix}-\sin\theta\\\cos\theta\end{bmatrix}.
$$

**Physical assumption:** the ground-relative velocity of the material point of each wheel in contact with the ground is zero at the instant of contact. This does not mean that the same material point remains stationary at all times.

For a wheel, the contact-point velocity is the sum of the velocity of $P$ and the contributions due to chassis and wheel rotation. In differential-axle geometry, these contributions are longitudinal. There is therefore a scalar $c$ such that:

$$
\mathbf v_Q=\mathbf v_P+c\mathbf u=\mathbf 0.
$$

Taking the dot product with $\mathbf n$ is a valid linear operation on this equality. Since $\mathbf n^\mathsf T\mathbf u=0$, it gives:

$$
\boxed{-\dot x\sin\theta+\dot y\cos\theta=0.}
$$

This equality expresses the absence of lateral velocity at $P$. It is a **consequence** of no-slip rolling; by itself, it does not describe all longitudinal rolling conditions.

By defining $v=\mathbf u^\mathsf T\mathbf v_P$ and $\omega=\dot\theta$, we obtain:

$$
\boxed{\dot x=v\cos\theta,\qquad \dot y=v\sin\theta,\qquad\dot\theta=\omega.}
$$

The nonholonomic nature means here that the constraint applies to velocities and cannot be reduced to a position constraint $F(x,y,\theta)=0$. For example, the admissible directions $g_1=(\cos\theta,\sin\theta,0)$ and $g_2=(0,0,1)$ have a bracket $[g_1,g_2]=(\sin\theta,-\cos\theta,0)$ outside their span: the distribution is not integrable. The robot can reach a laterally offset position through a maneuver, without being able to perform an instantaneous lateral translation.

## 3. Control-loop diagram

```mermaid
flowchart TD
  R["Reference: pose, velocities, accelerations"] --> K["Pose error and kinematic law"]
  K -->|"Target and derivative"| D["Regularized dynamic law"]
  D -->|"Desired acceleration"| I["Identified interface and limits"]
  I --> S["Addition of command disturbances"]
  X["Known sinusoids"] --> S
  S --> G["Command guard"]
  G --> B["Driver, motor controllers, and robot"]
  B --> M["Odometry and IMU"]
  M -->|"Pose"| K
  M --> F["Velocity filters"]
  F -->|"Measured velocities"| D
  F -->|"Analytical target derivative"| K
```

The reference defines the desired motion. The kinematic loop corrects the pose; the dynamic loop corrects the realization of the target velocities. The interface converts accelerations into commands compatible with the hardware. The guard can reject a command or disable motion: it is not part of the ideal convergence proof.

## 4. Errors and kinematic control

### 4.1 Coordinate transformation

The displacement to the reference is $\Delta p=(x_r-x,y_r-y)^\mathsf T$. The matrix

$$
R(\theta)=\begin{bmatrix}\cos\theta&-\sin\theta\\\sin\theta&\cos\theta\end{bmatrix}
$$

transforms coordinates from the robot frame to the fixed frame. Since $R^{-1}=R^\mathsf T$, the coordinates of $\Delta p$ in the robot frame are:

$$
\begin{bmatrix}e_1\\e_2\end{bmatrix}=R(\theta)^\mathsf T\Delta p,
\qquad e_3=\operatorname{atan2}(\sin(\theta_r-\theta),\cos(\theta_r-\theta)).
$$

Therefore:

$$
\boxed{\begin{aligned}
e_1&=\cos\theta(x_r-x)+\sin\theta(y_r-y),\\
e_2&=-\sin\theta(x_r-x)+\cos\theta(y_r-y).
\end{aligned}}
$$

Only $\theta$ is involved in this rotation because the displacement is expressed in **the actual robot frame**. The reference orientation appears in $e_3$ and in the evolution of the reference. There is no need to assume $\theta=\theta_r$.

### 4.2 Error dynamics

By differentiating the previous expressions and using the kinematic models of the robot and the reference:

$$
\boxed{\begin{aligned}
\dot e_1&=-v+\omega e_2+v_r\cos e_3,\\
\dot e_2&=-\omega e_1+v_r\sin e_3,\\
\dot e_3&=\omega_r-\omega.
\end{aligned}}
$$

The last identity is local on a continuous representation of the angle, except at the discontinuity of the normalization function. The sine and cosine remain well-defined on the circle.

### 4.3 Control law

The unconstrained target is:

$$
\boxed{v_c=v_r\cos e_3+k_1e_1,\qquad
\omega_c=\omega_r+k_2v_re_2+k_3\sin e_3,}
$$

with $k_1,k_2,k_3>0$. The term $k_1e_1$ corrects the longitudinal error; the two additional terms in $\omega_c$ correct the lateral and orientation errors.

The code then projects each target onto its allowed range. The ideal proofs that follow assume this projection is inactive.

The derivatives used by the dynamic loop are calculated analytically:

$$
\begin{aligned}
\dot v_c&=\dot v_r\cos e_3-v_r\sin e_3\dot e_3+k_1\dot e_1,\\
\dot\omega_c&=\dot\omega_r+k_2(\dot v_re_2+v_r\dot e_2)+k_3\cos e_3\dot e_3.
\end{aligned}
$$

In the code, the velocities in the $\dot e$ identities are replaced by filtered measurements. Outside the projection limits, the target derivative is set to zero; at the boundary, an outward-pointing derivative is cancelled. The projected target is differentiable almost everywhere, but not necessarily at regime changes.

## 5. Lyapunov analysis and convergence

### 5.1 Definitions and scope of the theorems

**Definition — Lyapunov stability.** An equilibrium is stable if every trajectory starting sufficiently close remains as close as desired. It is asymptotically stable if it is stable and trajectories in a neighborhood converge to it.

**Direct method, local autonomous version.** For a sufficiently regular system with the zero equilibrium, a continuously differentiable, positive-definite function $V$ satisfying $\dot V\le0$ establishes local stability. If $\dot V$ is negative definite, it establishes local asymptotic stability. For a time-dependent system, additional uniformity conditions are required.

**LaSalle's invariance principle, autonomous version.** On a compact positively invariant set, if $\dot V\le0$, trajectories approach the largest invariant set contained in $\{\dot V=0\}$. This principle does not state that every point where $\dot V=0$ is an equilibrium, nor that this set is reduced to zero.

**Barbalat's lemma.** A uniformly continuous function whose integral over $[0,\infty)$ converges tends to zero. A common application is to establish the integrability of a square and the regularity of its variations.

Stability is not controllability: the former describes the evolution under a given control input; the latter concerns the states that can be reached using admissible control inputs.

### 5.2 Candidate function construction

We choose:

$$
\boxed{L(e)=\tfrac12(e_1^2+e_2^2)+\frac{1-\cos e_3}{k_2}.}
$$

**Design choice.** The quadratic terms measure position. The term $1-\cos e_3$ respects the periodicity of the angle, and its derivative produces $\sin e_3$. The coefficient $1/k_2$ allows exact cancellation with the lateral term of the control law.

Near zero, $1-\cos e_3=e_3^2/2+O(e_3^4)$: $L$ is locally positive definite. Treating radians as dimensionless, $k_2$ has units m⁻² and all terms in $L$ have units m². This is not mechanical energy.

### 5.3 Derivative calculation

Under the ideal assumption $v=v_c$, $\omega=\omega_c$:

$$
\begin{aligned}
\dot L
&=e_1(-v+\omega e_2+v_r\cos e_3)
 +e_2(-\omega e_1+v_r\sin e_3)
 +\frac{\sin e_3}{k_2}(\omega_r-\omega)\\
&=e_1(-v+v_r\cos e_3)+v_re_2\sin e_3
 +\frac{\sin e_3}{k_2}(\omega_r-\omega)\\
&=\boxed{-k_1e_1^2-\frac{k_3}{k_2}\sin^2e_3\le0.}
\end{aligned}
$$

The terms $\omega e_1e_2$ cancel due to the geometry; the terms $v_re_2\sin e_3$ cancel due to the choice of controller and $L$.

**Immediate conclusion:** $L$ does not increase. **Non-immediate conclusion:** $e_2\to0$. The derivative is only negative semidefinite and does not contain $e_2^2$.

### 5.4 A case in which convergence can be proven

Consider the ideal autonomous case $v_r=v_0>0$, $\omega_r=\omega_0$ constant. Choose a sublevel set $L\le c<2/k_2$ around $e_3=0$. It is compact and invariant and excludes the opposite orientation $e_3=\pi$.

In this domain, $\dot L=0$ implies $e_1=0$ and $e_3=0$. To remain there, $\dot e_3=0$ is also required. However:

$$
\dot e_3=-k_2v_0e_2 \quad\Longrightarrow\quad e_2=0.
$$

The largest invariant set is therefore the origin. **LaSalle establishes local asymptotic convergence in this ideal case.**

For a time-varying reference, a non-autonomous analysis and appropriate excitation and regularity assumptions are required. For our finite-duration paths, $v_r$ becomes zero at the stop: a residual lateral error may remain. Therefore, this calculation does not imply global asymptotic convergence for all real-world trials.

### 5.5 Effect of velocity error

If $v=v_c+\varepsilon_v$ and $\omega=\omega_c+\varepsilon_\omega$, then:

$$
\boxed{\dot L=-k_1e_1^2-\frac{k_3}{k_2}\sin^2e_3
-e_1\varepsilon_v-\frac{\sin e_3}{k_2}\varepsilon_\omega.}
$$

The last two terms may be positive. They motivate an inner loop to reduce velocity errors. Simply combining two stable loops is not sufficient to prove the stability of their cascade with delays and saturations.

## 6. Regularized dynamic control

### 6.1 Implemented law

The inner loop uses:

$$
\boxed{a^*=\dot\nu_c-\Lambda\varepsilon-P\operatorname{sat}(\varepsilon/\phi),}
$$

with $\Lambda=\mathrm{diag}(\lambda_v,\lambda_\omega)$, $P=\mathrm{diag}(\rho_v,\rho_\omega)$ and, component-wise:

$$
\operatorname{sat}(s)=\begin{cases}-1&s<-1,\\s&|s|\le1,\\1&s>1.\end{cases}
$$

The feedforward term $\dot\nu_c$ follows target variations; the linear term damps the error; the saturated term provides a bounded correction. $\phi_i$ defines the boundary-layer width. Replacing the sign function with saturation reduces command discontinuity, without guaranteeing the absence of all oscillations.

### 6.2 Ideal result per axis

Assume for an axis $i$ a perfect realization $\dot\nu_i=a_i^*+w_i$, where $w_i$ is an acceleration disturbance. Then:

$$
\dot\varepsilon_i=-\lambda_i\varepsilon_i-
\rho_i\operatorname{sat}(\varepsilon_i/\phi_i)+w_i.
$$

For $W_i=\varepsilon_i^2/2$:

$$
\dot W_i=-\lambda_i\varepsilon_i^2-
\rho_i\varepsilon_i\operatorname{sat}(\varepsilon_i/\phi_i)+\varepsilon_iw_i.
$$

Without disturbance, $\dot W_i\le-2\lambda_iW_i$ and therefore:

$$
|\varepsilon_i(t)|\le |\varepsilon_i(0)|e^{-\lambda_i t}.
$$

If $|w_i|\le\overline w_i$, outside the boundary layer:

$$
\dot W_i\le-\lambda_i\varepsilon_i^2-(\rho_i-\overline w_i)|\varepsilon_i|.
$$

The choice $\rho_i>\overline w_i$ is a sufficient condition for strict decrease outside the layer. Inside:

$$
\dot\varepsilon_i=-(\lambda_i+\rho_i/\phi_i)\varepsilon_i+w_i.
$$

If the layer is reached and remains invariant, an ultimate bound is obtained:

$$
\limsup_{t\to\infty}|\varepsilon_i(t)|\le
\frac{\overline w_i}{\lambda_i+\rho_i/\phi_i}.
$$

**Limitation of this analysis:** the configured gains do not come from a certified experimental bound on $w_i$. The injected velocity disturbances are not directly this $w_i$. The real interface does not exactly realize $\dot\nu=a^*$.

## 7. Identification and velocity interface

### 7.1 Model origin

For each axis, the complete command-to-measurement chain is approximated by:

$$
\boxed{T_i\dot\nu_i(t)+\nu_i(t)=K_i u_i(t-d_i).}
$$

This is an **empirical first-order model with delay**, chosen to represent a static gain, a gradual response, and latency. It includes the existing motor controllers; it is not a torque equation taken from the paper.

For a step input $U$, starting from rest, the model predicts after the delay:

$$
\nu_i(t)=K_iU\left(1-e^{-(t-d_i)/T_i}\right),\qquad t\ge d_i.
$$

Thus, $K_i$ is the final output/input ratio, $T_i$ is the time required after the delay to reach 63.2% of the final value, and $d_i$ is the apparent delay. This step response explains the parameters; the ramp tests were fitted by simulation of the recorded signal.

### 7.2 Numerical procedure recovered from the analyses

For raw commands and a quantized approximation, the scripts simulate the model and minimize:

$$
J(K,T,d)=\sum_{j\in\mathcal I_{\rm ajustement}}
\left[\widehat\nu(t_j;K,T,d)-\nu_{\rm mes}(t_j)\right]^2.
$$

The three parameters are fitted **together**, using `scipy.optimize.least_squares`, with bounds $K\in[0.5,1.5]$, $T\in[0.005,1]$ s, and $d\in[0,0.6]$ s, using several initial delay values. These bounds are numerical choices, not confidence intervals.

The command is reconstructed by holding the last known value on a grid. The quantized variant uses:

$$
Q(u)=\operatorname{trunc}(100u)/100,
$$

as an approximation of the driver conversion. The delay is evaluated by interpolation on the grid. The discrete model used is:

$$
\widehat\nu_{k+1}=a\widehat\nu_k+K(1-a)u_{d,k},\qquad a=e^{-h/T}.
$$

The simulated initial state is zero. Predictions are interpolated at the measurement timestamps; no numerical differentiation of the measured velocity is required.

| Axis | Selected data and signal | Fitting / validation |
|---|---|---|
| Translation | Last retained attempt of `identification_burger_01`, average of the two wheel-velocity feedback signals, quantized command | 5 ms grid; fit $0\le t<17.6$ s; validation $17.6\le t<27.2$ s |
| Rotation | `identification_rotation_01_export`, IMU gyroscope, quantized command | 2.5 ms grid; fit $0\le t<32$ s; validation $32\le t<50$ s |

The parameters used are:

| Axis | $K$ | $T$ (s) | $d$ (s) |
|---|---:|---:|---:|
| Translation | 0.9778083451 | 0.0670879121 | 0.0747534271 |
| Rotation | 0.97181 | 0.05108 | 0.10750 |

The translation corresponds to the `wheel_velocity_average_quantized_cmd` input in `model_results.json`. The rotation corresponds to `imu_quantized` in `fit_results.json`, rounded in the YAML file.

| Model validation | RMSE |
|---|---:|
| Translation, third reserved plateau of the first recording | 0.001742 m/s |
| Translation, second recording, unchanged parameters | 0.001288 m/s |
| Rotation, last two reserved rotations | 0.021265 rad/s |

**Unit caveat:** the translation analysis used the values of `/joint_states.velocity` as tangential velocities, after observing numerical consistency. Their convention must be confirmed on the installed driver: an articulation-velocity field does not guarantee units of m/s. The loop subsequently uses filtered odometry velocity; measurement errors and filters therefore introduce an additional deviation from the identified model.

The recovered source scripts are `bag_analysis/fit.py`, `bag_analysis_02/validate.py`, and `rotation_analysis/fit_rotation.py` in the analysis archives of the project. These archives are not automatically included in the ROS package. For full reproducibility of the published repository, include the scripts, JSON results, and exported data with their provenance. The values are traceable to the recovered results, but no statistical uncertainty on the parameters has been calculated.

### 7.3 Interface construction

Without delay or limits, consider:

$$
T_i\dot\nu_i+\nu_i=K_iu_i.
$$

We introduce an integrated reference state $z_i$ and define:

$$
\boxed{\dot z_i=a_i^*,\qquad u_i=\frac{z_i+T_i a_i^*}{K_i}.}
$$

By setting $\delta_i=\nu_i-z_i$:

$$
T_i\dot\delta_i+\delta_i=0,
\qquad
\delta_i(t)=\delta_i(0)e^{-t/T_i}.
$$

If $\delta_i(0)=0$, the ideal model gives $\nu_i=z_i$ and $\dot\nu_i=a_i^*$. Otherwise, the difference decays exponentially. **This property justifies the interface in the no-delay model.**

$z_i$ is an integrated state, not the measured velocity. Division by $K_i$ compensates for the gain; $T_i a_i^*$ provides anticipation of the first-order dynamics.

### 7.4 Delay and implementation limits

With the delay retained:

$$
T_i\dot\delta_i(t)+\delta_i(t)
=z_i(t-d_i)-z_i(t)+T_i[a_i^*(t-d_i)-a_i^*(t)].
$$

The error no longer follows a homogeneous equation. The `delay` parameters are recorded, but the code does not implement delay cancellation or a Smith predictor.

At each time step $\Delta t$, the interface practically implements:

$$
\begin{aligned}
\bar a_{i,k}&=\operatorname{clip}(a^*_{i,k},-a_{i,\max},a_{i,\max}),\\
z_{i,k+1}&=\operatorname{clip}(z_{i,k}+\Delta t\bar a_{i,k},z_{i,\min},z_{i,\max}),\\
a_{i,\rm eff}&=(z_{i,k+1}-z_{i,k})/\Delta t,\\
u_{i,k}^{\rm brut}&=(z_{i,k+1}+T_i a_{i,\rm eff})/K_i.
\end{aligned}
$$

The command then undergoes amplitude and slew-rate limits, followed by rounding to 12 decimal places. The bounded integrator prevents accumulation outside the permitted range; it does not constitute a general anti-windup proof for the entire cascade. The final limits and quantization may prevent realization of the requested acceleration.

## 8. Reference trajectories

The path frame is anchored to the robot pose at start-up. The initial orientation is selected to align the tangent with the robot.

With a phase $\sigma\in[0,2\pi]$:

| Trajectory | Local coordinates |
|---|---|
| Circle | $X=R\sin\sigma$, $Y=R(1-\cos\sigma)$ |
| Figure-eight | $X=a\sin\sigma$, $Y=b\sin(2\sigma)$ |

For the figure-eight, the anchor rotation is $\theta_0-\operatorname{atan2}(2b,a)$; for the circle, it is $\theta_0$.

For a regular curve $p(\sigma)$, denoting derivatives with respect to $\sigma$ by a prime:

$$
v_r=\sqrt{X'^2+Y'^2}\,\dot\sigma,
\qquad
\omega_r=\frac{X'Y''-Y'X''}{X'^2+Y'^2}\,\dot\sigma.
$$

Accelerations are obtained by analytical differentiation. The denominator does not vanish for the figure-eight configured with $a,b>0$.

The nominal phase rate is $\Omega=v_{\max}/R$ for the circle and $\Omega=v_{\max}/\sqrt{a^2+4b^2}$ for the figure-eight. In the latter case, `speed` is a speed limit, not a constant path speed.

During the initial ramp of duration $t_r$, with $s=t/t_r$:

$$
\dot\sigma=\Omega(3s^2-2s^3),\qquad
\sigma=\Omega t_r(s^3-\tfrac12s^4).
$$

The final ramp is symmetric. The path duration is $2\pi/\Omega+t_r$, followed by `settle` seconds of stabilization. Defaults: circle $R=0.4$ m, figure-eight $a=0.6$ m and $b=0.3$ m, `speed=0.05` m/s, 3 s ramps, 3 s stabilization. Total durations: approximately **56.3 s** and **112.6 s**.

## 9. Disturbances and robustness

Disturbances are added **after the interface**, before the guard:

$$
u_v^{\rm sent}=u_v+d_v^{\rm inj},\qquad
u_\omega^{\rm sent}=u_\omega+d_\omega^{\rm inj}.
$$

The symbols $d_i^{\rm inj}$ denote a command disturbance, distinct from the model delay $d_i$. By setting $s(t)=\max(0,t-5)$:

$$
\begin{aligned}
d_v^{\rm inj}(t)&=0.003E(t)\sin(2\pi s(t)/8),\\
d_\omega^{\rm inj}(t)&=0.02E(t)\sin(2\pi s(t)/11).
\end{aligned}
$$

For $S(x)=3c^2-2c^3$ with $c=\operatorname{clip}(x,0,1)$, the envelope is $E(t)=S((t-5)/3)S((t_f-t)/3)$, where $t_f$ is the end of the path before stabilization.

Modes: `none`, `linear`, `angular`, `both`. The injection is reduced if necessary to respect the final envelope; the nominal command outside the envelope is the default. A disturbance does not force a positive nominal command to move backwards.

These tests evaluate sensitivity to a known command disturbance. They are not tests involving calibrated external torque, imposed slipping, or load variation. The requested disturbance may also be modified by driver quantization.

## 10. Architecture and measurements

### 10.1 Task separation

| Executable | Responsibility | Rate |
|---|---|---|
| `burger_controller` | Acquisition, supervision, and cascade computation | 20 Hz computation |
| `burger_guard` | Validation and transmission to the driver | 50 Hz |
| `burger_visualization` | Path construction and publication | 1 Hz publication |
| `burger_recorder` | CSV recording and log status | Telemetry reception |
| `burger_report` | Analysis of a directory | Offline |

The computation thread uses a monotonic clock. It does not publish ROS messages, inspect the ROS graph, or write to disk. A separate I/O thread, within the controller process, handles callbacks and publications.

Measurement reading uses a non-blocking lock attempt; if unavailable, computation keeps its snapshot and checks its freshness. A bounded SPSC queue with 127 usable entries transfers results. An overflow triggers a fault. The ROS thread does not publish as valid a command computed more than 100 ms earlier and preserves its original timestamp.

Visualization and recording are two separate processes. Best-effort telemetry may lose messages; sequence numbers make it possible to detect losses. If recording is enabled, its status is monitored.

This separation reduces direct coupling with computation. It does not eliminate CPU, network, and memory sharing, and it does not guarantee hard real-time behavior.

### 10.2 Filtering and consistency

For each new measurement $x_k$ timestamped at $t_k$, the filter applies:

$$
x_{f,k}=x_{f,k-1}+(1-e^{-(t_k-t_{k-1})/\tau_f})(x_k-x_{f,k-1}).
$$

The time constants are 0.10 s for translation and 0.06 s for rotation. The filters add dynamics to the loop; they are not included in the ideal proof.

The code monitors timestamps, finite values, tracking errors, command producers, and the actual guard output. A local angular-odometry velocity correction is used only if a $2\pi$ jump signature is detected and corroborated by the IMU; it does not repair an upstream odometry position error.

The expected frames are `odom`, `base_footprint`, and `imu_link`. The gyroscope axis must be physically consistent with the robot's axis. Renaming a frame does not transform the data.

## 11. Configuration

The central file is [`config/burger.yaml`](config/burger.yaml), relative to this README located at the package root.

| Parameter | Translation | Rotation |
|---|---:|---:|
| $\lambda$ | 1 s⁻¹ | 1.5 s⁻¹ |
| $\rho$ | 0.006 m/s² | 0.025 rad/s² |
| $\phi$ | 0.015 m/s | 0.06 rad/s |
| Filter | 0.10 s | 0.06 s |
| Target and $z$ range | [0 ; 0.09] m/s | [−0.45 ; 0.45] rad/s |
| Maximum acceleration | 0.05 m/s² | 0.30 rad/s² |
| Interface command amplitude | 0.12 m/s | 0.55 rad/s |
| Maximum command slew rate | 0.10 m/s² | 0.60 rad/s² |

Kinematic gains: $k_1=0.5$ s⁻¹, $k_2=8$ m⁻², and $k_3=1$ s⁻¹, with radians treated as dimensionless for unit analysis. These are tuning choices, distinct from the identified parameters $K,T,d$.

The guard imposes an additional envelope: $|u_v|\le0.10$ m/s, $|u_\omega|\le0.8$ rad/s, and $|u_v\pm0.08u_\omega|\le0.15$ m/s. The latter expressions correspond to the wheel tangential velocities for a 0.160 m track width. These constants are defined in the code; therefore, not all thresholds can be modified through the YAML file.

The computation-period limit is 0.2 s and the command timeout is 0.3 s. The measured-velocity thresholds `max_v=0.15`, `max_w=0.7` are used for supervision and are distinct from the command limits. Parameters are loaded at start-up and remain fixed during a trial.

## 12. Build and launch

### 12.1 Expected layout

The package is installed in `~/turtlebot3_ws/src/nonlinear_robust_controller`. At its root:

| Path | Contents |
|---|---|
| `CMakeLists.txt`, `package.xml` | Build configuration and dependencies |
| `include/nonlinear_robust_controller/core.hpp` | Model, trajectories, cascade, and interface |
| `include/nonlinear_robust_controller/runtime.hpp` | States, queue, and telemetry schema |
| `src/` | Executable source files |
| `config/burger.yaml` | Parameters |
| `launch/hardware.launch.xml` | Launch file |
| `test/` | Tests |
| `docs/` | Optional supplementary documents |

### 12.2 Build and test

```bash
source /opt/ros/humble/setup.bash
cd "$HOME/turtlebot3_ws"
rosdep install --from-paths src/nonlinear_robust_controller --ignore-src -r -y
MAKEFLAGS="-j1" CMAKE_BUILD_PARALLEL_LEVEL=1 \
  colcon build --symlink-install --packages-select nonlinear_robust_controller \
  --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo -DBUILD_TESTING=ON
source install/setup.bash
colcon test --packages-select nonlinear_robust_controller --event-handlers console_direct+
colcon test-result --verbose
```

Resolve build and test errors before a trial. The provided transport tests use synthetic data in an isolated ROS domain; they do not replace verification on the robot.

### 12.3 Prepare the robot

Keep the usual Burger bringup running. Stop any other controllers, teleoperation nodes, and guards publishing to the same command topic. Use a clear area of floor and keep an accessible emergency stop method. The software guard does not cover its own failure or a complete computer failure.

Launch in the disarmed state:

```bash
source /opt/ros/humble/setup.bash
source "$HOME/turtlebot3_ws/install/setup.bash"
ros2 launch nonlinear_robust_controller hardware.launch.xml trajectory:=circle
```

By default, `allow_motion=false`: launching does not authorize movement.

### 12.4 Run a trajectory

Close the disarmed launch, then choose an example:

```bash
# Circle without disturbance
ros2 launch nonlinear_robust_controller hardware.launch.xml \
  trajectory:=circle disturbance:=none allow_motion:=true

# Figure-eight without disturbance — a separate launch, not simultaneously
ros2 launch nonlinear_robust_controller hardware.launch.xml \
  trajectory:=eight disturbance:=none allow_motion:=true

# Figure-eight with both disturbances — a separate launch
ros2 launch nonlinear_robust_controller hardware.launch.xml \
  trajectory:=eight disturbance:=both allow_motion:=true
```

In a second terminal:

```bash
source /opt/ros/humble/setup.bash
source "$HOME/turtlebot3_ws/install/setup.bash"
ros2 service call /burger_controller/start std_srvs/srv/Trigger '{}'
```

A positive response means that the request was accepted. Wait for the `RUNNING` state. The controller arms the guard itself; there is no need to enable it manually.

Operator stop:

```bash
ros2 service call /burger_controller/stop std_srvs/srv/Trigger '{}'
```

Disable the guard:

```bash
ros2 service call /burger_guard/disable std_srvs/srv/Trigger '{}'
```

One attempt is allowed per launch. After `FAULT`, diagnose the cause and relaunch; a measurement becoming valid again does not automatically restart the robot. After `DONE`, let the robot come to a stop, then close the launch with Ctrl+C to finalize the log.

### 12.5 Arguments

| Argument | Values | Default |
|---|---|---|
| `trajectory` | `circle`, `eight` | `circle` |
| `disturbance` | `none`, `linear`, `angular`, `both` | `none` |
| `allow_motion` | `true`, `false` | `false` |
| `stamped_cmd_vel` | `true` if the driver expects `TwistStamped` | `false`, therefore `Twist` |
| `visualization` | Enables the path publisher, not the RViz application | `true` |
| `recording` | Enables recording and its monitoring | `true` |
| `params_file` | Absolute YAML path | Installed package YAML |

Example of a custom configuration:

```bash
ros2 launch nonlinear_robust_controller hardware.launch.xml \
  params_file:=/home/ubuntu/ma_configuration.yaml \
  trajectory:=eight disturbance:=none allow_motion:=true
```

Explicit launch arguments override the corresponding YAML parameters. Keep recording enabled for comparison trials.

## 13. Visualization and analysis

### 13.1 RViz

In RViz2, select `Fixed Frame = odom` or the configured frame. Add two `Path` displays: `/reference_path` and `/actual_path`, using different colors. The visualization process must be active; the paths appear after tracking starts. The reference contains 181 poses and the measured path contains at most 1000 poses.

The displayed actual path corresponds to odometry, not an external trajectory measurement.

### 13.2 Logs and report

The program displays the `JOURNAL` directory, then `RESULT` when it closes. The default path retains the name `~/burger_cpp_results/`. Each trial contains `telemetry.csv`, `parameters.txt`, and `status.txt`.

```bash
ros2 run nonlinear_robust_controller burger_report \
  "$HOME/burger_cpp_results/eight_NUMERO"
```

The report calculates errors over the `RUNNING` samples. With $p_k=\sqrt{e_{1,k}^2+e_{2,k}^2}$:

$$
\operatorname{RMSE}_p=\sqrt{\frac{\sum_k\Delta t_k p_k^2}{\sum_k\Delta t_k}},\qquad
\operatorname{RMSE}_\theta=\sqrt{\frac{\sum_k\Delta t_k e_{3,k}^2}{\sum_k\Delta t_k}}.
$$

Dynamic errors and RMS disturbances are weighted in the same way. Limitation fractions are proportions of samples. Final values are those of the last active sample, and maxima are sampled maxima.

`compute_max_s` measures the instrumented computation duration. `compute_to_publish_max_s` measures the delay until the software-side publication callback; it is not the delay until the motor physically acts.

`complete=1` means that the final state is `DONE`, with no detected sequence loss or overflow, and with `logging_ok=1`. **Also** check `commands_not_published`, the limitations, and the other indicators: `complete` alone does not certify the overall quality of the trial.

To share the results:

```bash
tar -czf "$HOME/resultat_controleur.tar.gz" \
  -C "$HOME/burger_cpp_results" eight_NUMERO
```

### 13.3 Troubleshooting

| Symptom | Check |
|---|---|
| Service unavailable | Overlay sourced, process running, consistent ROS domain |
| Start rejected | `allow_motion`, fresh measurements, stationary state, guard and log ready |
| Stale or future timestamp | Clocks, timestamps, `use_sim_time=false`, sensor reception |
| Excessive period | Raspberry Pi load, timing log, other processes |
| Concurrent commands | Stop teleoperation, navigation, or another controller |
| Paths not visible | `visualization`, `RUNNING` state, topics, and Fixed Frame |
| Angular-velocity fault | Inspect IMU, raw odometry, and any correction; do not arbitrarily increase the threshold |

## 14. Experimental results

The two reports below were obtained on the robot and shared during development. They concern the figure-eight with 2253 active samples per trial. The figures are observations, not guaranteed performance.

| Indicator | No disturbance | Linear and angular disturbances |
|---|---:|---:|
| Directory | `eight_1796914930741656` | `eight_1796914307651116` |
| State | DONE | DONE |
| Odometric position RMSE | 1.368 mm | 1.610 mm |
| Maximum position error | 4.256 mm | 3.969 mm |
| Orientation RMSE | 0.002803 rad | 0.004596 rad |
| Maximum orientation error | 0.011494 rad | 0.015995 rad |
| Final position error | 1.002 mm | 2.516 mm |
| Linear dynamic RMSE | 0.003842 m/s | 0.003906 m/s |
| Angular dynamic RMSE | 0.010989 rad/s | 0.012249 rad/s |
| Linear disturbance RMS | 0 | 0.002012 m/s |
| Angular disturbance RMS | 0 | 0.013463 rad/s |
| P99 period | 50.070 ms | 50.093 ms |
| Maximum period | 50.136 ms | 50.167 ms |
| Maximum computation time | 0.095 ms | 0.164 ms |
| Maximum computation-to-publication delay | 1.577 ms | 3.491 ms |
| Limitation fraction | 0 | 0 |
| Missing messages / overflows / unpublished commands | 0 / 0 / 0 | 0 / 0 / 0 |

Both trajectories finish without a fault or reported limitation. Under disturbances, the position RMSE increases by approximately 18% and the orientation RMSE by approximately 64%, while remaining low in the odometry frame.

A single trial per condition is not sufficient to separate the effect of disturbances from robot variability. The absence of saturation in these trials does not imply that the limits would remain inactive for other trajectories or initial states. The indicators `world_accuracy_verified=false` and `torque_verified=false` remain explicitly valid.

## 15. Limitations and further validation

The mathematical proof applies to clearly stated ideal models. The implementation adds delays, filters, projection, discretization, quantization, and supervision. A complete proof accounting for these mechanisms is not provided.

To strengthen the evaluation:

1. Repeat and alternate trials with/without disturbance using identical configurations; record battery level, surface, load, and initial conditions.
2. Compare longitudinal and lateral errors, transients, and spectra, not only a global RMSE.
3. Perform a controlled comparison with and without the robust term to isolate its contribution, while keeping the safety protections.
4. Measure the trajectory using an independent external reference to quantify wheel slip and odometry drift.
5. Archive the identification scripts, driver unit conventions, measurement exports, and software versions.
6. Study a bound on uncertainties and a cascade analysis with delay before making any general claim of guaranteed robustness.

The result experimentally demonstrated at this stage is accurate odometric tracking over two figure-eight trials, with a regular update rate and a known command disturbance. It does not demonstrate physical torque regulation or millimeter-level absolute accuracy on the ground.

## 16. References

**[1]** Ghania Zidani, Said Drid, Larbi Chrifi-Alaoui, Djemai Arar, and Pascal Bussy, “Robust Nonlinear Control of a Mobile Robot,” *Journal of Electrical Engineering & Technology*, vol. 11, no. 4, pp. 1012–1019, 2016. DOI: [10.5370/JEET.2016.11.4.1012](https://doi.org/10.5370/JEET.2016.11.4.1012). Section 7.3 is the reference for the Lyapunov / dynamic sliding-mode combination. The loop diagram in this README is specific to the project; it is not a reproduction of a figure from the paper.

**Internal implementation sources:** `include/nonlinear_robust_controller/core.hpp`, `runtime.hpp`, `ros_common.hpp`, `src/controller.cpp`, `src/guard.cpp`, `src/report.cpp`, `config/burger.yaml`, and `launch/hardware.launch.xml`.

**Internal identification sources:** `bag_analysis/fit.py` and `model_results.json`; `bag_analysis_02/validate.py` and `validation_results.json`; `rotation_analysis/fit_rotation.py` and `fit_results.json`. These names identify the analysis archives consulted; their presence in the ROS repository must be ensured separately to reproduce the fits.

**Tracking-result sources:** `burger_report` reports from the `eight_1796914930741656` and `eight_1796914307651116` directories, shared by the operator. No confidence interval or additional trial has been invented in this document.
