# Modern Robotics: Lie-Group Kinematics & Geometric Nonlinear Control

Lie-group kinematics library and geometric vs. linear nonlinear control case studies developed for **MEC E 651: Modern Robotics — Analysis and Control** in MATLAB/Simulink and Simscape Multibody (`R2023b`).

The repository pairs a verified $SO(3) / SE(3)$ screw-theory kinematics library (`matlab/kinematics/`) with three Simulink/Simscape control benchmarks on $S^1$, $SO(3)$, and $SE(3)$, highlighting why manifold-aware geometric controllers succeed where local Euler-angle linearizations fail.

---

## Control Case Studies & Key Results

| System | Configuration Space | Linear / Local Controller | Geometric / Nonlinear Controller | Highlight Benchmark |
| :--- | :---: | :--- | :--- | :--- |
| **Kinematic Car** | $S^1 \times \mathbb{R}^2$ | Proportional heading-to-point ($k_v, k_\gamma$) | Lyapunov pose control (Aicardi et al., 1995) | Limit cycle vs. asymptotic full-pose stabilization |
| **Rigid Satellite** | $SO(3)$ | ZYX Euler-angle PD (`sate_lin_crtl`) | Distinct-weight $SO(3)$ PD (Chaturvedi et al., 2011) | Gimbal-lock divergence vs. $(2\pi/3, 2\pi/3, 2\pi/3)$ convergence |
| **6-DoF Quadrotor** | $SE(3)$ | Cascaded NED/Euler PD (Corke, 2017) | Geometric $SE(3)$ tracking (Lee et al., 2010) | Inverted $[0, \pi, 0]$ figure-8 recovery ($0.0043\text{ m}$ final error) |

### 1. Kinematic Car — Unicycle Steering & Pose Stabilization (`matlab/car_kinematic/`)
Plant kinematics ($\ell = 1\text{ m}$):
$$\dot{x} = v\cos\theta, \qquad \dot{y} = v\sin\theta, \qquad \dot{\theta} = \frac{v}{\ell}\tan\gamma$$

- **Heading-to-Point (`Kinematic_car.slx`):** $v = k_v \sqrt{(x_{\text{ref}}-x)^2 + (y_{\text{ref}}-y)^2}$ and $\gamma = k_\gamma(\theta_{\text{ref}} \ominus \theta)$ using shortest signed difference on $S^1$ (`angdif.m`). Converges to $(10, -8)\text{ m}$ for $(k_v, k_\gamma) = (1.5, 2.9)$, and enters a sustained limit cycle for $(2.0, 1.8)$.
- **Nonlinear Pose Control (`Kinematic_car_d.slx`):** Introduces $\omega = k_\omega \alpha + k_v \frac{\sin\alpha\cos\alpha}{\alpha}(\alpha + \beta)$ with $\gamma = \operatorname{atan2}(\omega\ell, v)$ to stabilize full 2D pose $(x_{\text{ref}}, y_{\text{ref}}, \theta_{\text{ref}})$ at $(5, 8, 0)$ and $(-10, -4, -\pi/2)$.

| Heading Limit Cycle ($k_v = 2.0, k_\gamma = 1.8$) | Nonlinear Full-Pose Stabilization to $(5, 8, 0)$ |
| :---: | :---: |
| ![Kinematic Car Limit Cycle](assets/K_lin_LimC_Y%20vs%20X.png) | ![Kinematic Car Nonlinear Pose](assets/K_Nonlin_comb1.png) |

---

### 2. Rigid Satellite — Attitude Control on $SO(3)$ (`matlab/satellite_so3/`)
- **Linear Euler PD (`satellite_simulink.slx`):** Computes $\tau = K_p (q_{\text{ref}} - q) - K_d \dot{q}$ in roll-pitch-yaw $(\phi, \theta, \psi)$, mapping body angular rate $\omega^b$ via `ang_derivative.m`. Works for small commands $(\pi/6, \pi/6, \pi/6)$ but diverges catastrophically at $(2\pi/3, 2\pi/3, 2\pi/3)$ near $t \approx 21.2\text{ s}$ due to Euler kinematic coupling and coordinate singularity.
- **Geometric $SO(3)$ Control (`satellite_simulink_E.slx`):** Implements the globally almost-everywhere stable attitude controller on $SO(3)$:
$$\tau = -K_v \omega^b - K_p \sum_{i=1}^{3} \alpha_i \, e_i \times \left(R_{\text{ref}}^T R e_i\right), \qquad \alpha = [2, 4, 6]$$
  which converges cleanly to $R_{\text{ref}} = R_z(2\pi/3) R_y(2\pi/3) R_x(2\pi/3)$ ($\|R_{\text{final}} - R_{\text{ref}}\|_F = 0.0038$).

| Linear Euler PD at $(2\pi/3, 2\pi/3, 2\pi/3)$ — Diverges | Geometric $SO(3)$ PD at $(2\pi/3, 2\pi/3, 2\pi/3)$ — Converges |
| :---: | :---: |
| ![Satellite Linear Divergence](assets/Satellite_D.png) | ![Satellite Geometric Convergence](assets/Satellite_G.png) |

---

### 3. 6-DoF Quadrotor — Figure-8 Tracking & Inverted Recovery on $SE(3)$ (`matlab/quadrotor_se3/`)
Simscape Multibody rigid-body drone ($m = 1.216\text{ kg}$, NED frame, downward thrust $f_d = z \cdot R e_3$) tracking the 3D figure-8 trajectory ($l_M = 2\text{ m}, l_m = 1\text{ m}, h = 2\text{ m}, t_c = 10\text{ s}$):
$$p_{N,\text{ref}}(t) = l_M \sin\frac{2\pi t}{t_c}, \quad p_{E,\text{ref}}(t) = \frac{l_m}{2}\sin\frac{4\pi t}{t_c}, \quad p_{D,\text{ref}}(t) = -\frac{h}{2}\sin\frac{2\pi t}{t_c} - 2$$

- **Cascaded Linear PD (`quadcopter_Linear_new.slx`, `quadcopter_Linear_C.slx`):** Stabilizes hover at $[1, 1, -2, \pi/2]$ and tracks the figure-8 from upright hover with noticeable phase lag; restricted to small attitude angles around hover.
- **Geometric $SE(3)$ Tracking (`quadcopter_simulink_D.slx`):** Constructs singularity-free desired orientation $R_{\text{ref}} = [v_1, v_2, v_3] \in SO(3)$ from thrust vector $z = k_P(p_{\text{ref}} - p) + k_V(\dot{p}_{\text{ref}} - v) + m\ddot{p}_{\text{ref}} - m g e_3$ and computes attitude error $e_R = \frac{1}{2}(R^T R_{\text{ref}} - R_{\text{ref}}^T R)^\vee$ directly on $SO(3)$. Starting **completely upside-down** at $[\phi(0), \theta(0), \psi(0)] = [0, \pi, 0]$ and $p_D(0) = -4\text{ m}$, the quadrotor flips upright and locks onto the figure-8 ($0.0043\text{ m}$ final position error at $t = 20\text{ s}$).

| Cascaded Linear PD (Upright Start) | Geometric $SE(3)$ Tracking (Inverted $[0, \pi, 0]$ Start) |
| :---: | :---: |
| ![Quadrotor Linear Figure-8](assets/Quadcopter_C.png) | ![Quadrotor Geometric Inverted Recovery](assets/Quadcopter_E.png) |

---

## Lie-Group Kinematics Library (`matlab/kinematics/`)

| Function | Domain / Map | Description |
| :--- | :--- | :--- |
| `skew`, `skew2`, `skew_inv` | $\mathbb{R}^3 \leftrightarrow \mathfrak{so}(3)$ | Hat $(\cdot)^\wedge$, squared skew $\hat{v}^2$, and vee $(\cdot)^\vee$ operators |
| `Matexp`, `AxisAng_R`, `Rot_ref` | $\mathfrak{so}(3) \leftrightarrow SO(3)$ | Rodrigues' exponential map, singularity-safe axis-angle log, elementary rotations |
| `Twist_to_Pose`, `Pose_to_Twist`, `Screw_to_Pose` | $\mathfrak{se}(3) \leftrightarrow SE(3)$ | Matrix exponential/logarithm on $SE(3)$ (including pure translations) and screw parameterization |
| `Adj`, `Body_V_TwC`, `Sp_V_TwC` | $SE(3) \to \mathbb{R}^{6\times 6}$ | Adjoint transformation $\text{Ad}_T$ and body/spatial velocity twist mappings |
| `euler_R_ZYX`, `euler_R_ZYZ`, `euler_angles`, `R_to_EulAng` | Euler $\leftrightarrow SO(3)$ | ZYX/ZYZ Euler rotation matrices and extraction |
| `R_to_Q`, `Q_to_R` | $SO(3) \leftrightarrow S^3$ | Singularity-free Shepperd quaternion conversion and inverse |
| `manipulator_poe_demo` | $SE(3)$ PoE | 4-DoF PPPR manipulator Product-of-Exponentials FK and spatial/body Jacobians |

---

## Repository Structure

```text
robotics-lie-group-and-geometric-control/
├── README.md
├── LICENSE
├── .gitignore
├── assets/                                  # Simulation result plots for README
├── docs/
│   └── project_spec.pdf                     # Original MEC E 651 project specification
├── matlab/
│   ├── startup.m                            # Single entry point adding all MATLAB paths
│   ├── kinematics/                          # SO(3)/SE(3) Lie-group library & PoE demo
│   ├── common/                              # angdif, wrap2pi, ang_derivative, R2e, path_gen
│   ├── controllers/                         # Standalone controller functions (NLC_w, satellite_NLC, Quad_Geo_Ctrl, ...)
│   ├── car_kinematic/                       # run_kinematic_car.m, Kinematic_car.slx, Kinematic_car_d.slx
│   ├── satellite_so3/                       # run_satellite_*.m, satellite_simulink*.slx, satellite.stl
│   └── quadrotor_se3/                       # run_quadrotor_*.m, quadcopter_*.slx, drone.stl
├── scripts/
│   └── run_all_simulations.m                # Automated mtree, unit test, and Simulink verification
└── tests/
    └── test_kinematics.m                    # matlab.unittest suite verified against built-ins
```

---

## Requirements & How to Run

Verified on **MATLAB R2023b** with:
- **Simulink**
- **Simscape** & **Simscape Multibody** (required for rigid-body satellite and quadrotor `.stl` models)
- **Robotics System Toolbox** (required for `tests/test_kinematics.m` comparisons against `axang2rotm`, `eul2rotm`, `quat2rotm`)

```matlab
run('matlab/startup.m')

% Run Lie-group kinematics & helper unit tests
runtests('tests/test_kinematics.m')

% Run individual case studies (pass an output directory to export PNGs)
run_kinematic_car;
run_satellite_linear;
run_satellite_nonlinear;
run_quadrotor_linear;
run_quadrotor_geometric;

% Or run full headless verification (mtree + unit tests + all Simulink models)
run_all_simulations
```

---

## References

1. P. Corke, *Robotics, Vision and Control: Fundamental Algorithms in MATLAB*, Springer, 2nd ed., 2017.
2. M. Aicardi, G. Casalino, A. Bicchi, and A. Balestrino, "Closed loop steering of unicycle-like vehicles via Lyapunov techniques," *IEEE Robotics & Automation Magazine*, 2(1):27–35, 1995.
3. N. A. Chaturvedi, A. K. Sanyal, and N. H. McClamroch, "Rigid-body attitude control: Using rotation matrices for continuous, singularity-free control laws," *IEEE Control Systems Magazine*, 31(3):30–51, 2011.
4. T. Lee, M. Leok, and N. H. McClamroch, "Geometric tracking control of a quadrotor UAV on SE(3)," *Proc. 49th IEEE Conference on Decision and Control (CDC)*, pp. 5420–5425, 2010.
