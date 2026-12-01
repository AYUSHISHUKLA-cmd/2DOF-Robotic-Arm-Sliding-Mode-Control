# 2-DOF Planar Robotic Manipulator: Trajectory Tracking (PID vs. Sliding Mode Control)

Nonlinear dynamic simulation in MATLAB comparing a standard **PID Controller** against a **Boundary-Layer Sliding Mode Controller (SMC)** for trajectory tracking of a 2-link planar robotic arm under **+25% payload mass uncertainty** and **external sinusoidal disturbances** (`t ≥ 4 s`).

## System Model & Control Law

* **Euler–Lagrangian Dynamics:** `M(q)q̈ + C(q, q̇)q̇ + G(q) = τ + τ_dist`
* **Sliding Surface:** `s = ė + Λe`
* **Boundary-Layer Control Law:** `τ = M̂(q)q̈r + Ĉ(q, q̇)q̈r + Ĝ(q) + K · tanh(s / φ)` (eliminates high-frequency actuator chattering while preserving robustness against unmodeled payload variations)

## Simulation Results

![Trajectory Tracking Comparison](tracking_comparison.png)

## Quantitative Performance (Trajectory Tracking RMSE)

| Controller | Joint 1 RMSE | Joint 2 RMSE | Disturbance & Uncertainty Handling |
| :--- | :---: | :---: | :--- |
| **PID Controller** | 6.670° | 2.286° | Exhibits steady-state oscillation under +25% payload uncertainty & external disturbance (`t ≥ 4 s`) |
| **Boundary-Layer SMC** | **1.037°** | **0.633°** | **84.5% error reduction** on Joint 1; chatter-free joint torques via `tanh(s/φ)` smoothing |


