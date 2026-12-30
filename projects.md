---
layout: default
title: Projects
permalink: /projects/
---

# Open-Source Tools &amp; Planning Benchmarks

## Open Source (Apache-2.0)

- **[pnc-diag-mcp](https://github.com/VictorLiu0725/pnc-diag-mcp)** (`pip install pnc-diag-mcp` / `uvx pnc-diag-mcp`) — Offline pre-triage CLI and read-only MCP server for ROS 2 (`.mcap`, `.db3`) and ROS 1 (`.bag`) recordings with zero ROS installation. Audits topic rates, P95 jitter, gaps, and timestamp regressions without deserializing message payloads.

## C++17 / Multi-Language Planning &amp; Control Benchmarks

Standalone showcase repositories with reproducible metrics, ablation plots, and demo captures:

- **[bayesian-mpdm-behavior-planner](https://github.com/VictorLiu0725/bayesian-mpdm-behavior-planner)** — Bayesian MPDM v4.6: multi-world behavioral planner with windowed Bayesian intent filtering and explicit tail-mass accounting across C++17, Python, and zero-toolbox MATLAB.
- **[eudm-ros-free-behavior-planner](https://github.com/VictorLiu0725/eudm-ros-free-behavior-planner)** — Bayesian EUDM v2.0 (DCP-Tree + Conditional Focused Branching 8-world evaluation) in C++17, Python, and zero-toolbox MATLAB with bit-matched cross-language parity.
- **[gamecilqr-autonomous-driving](https://github.com/VictorLiu0725/gamecilqr-autonomous-driving)** — Contingency AL-iLQGames v2.0: pure C++17 STL coupled Feedback Nash Riccati solver with 0.5 s shared-prefix dual-branch contingency tree and coupled active-set box constraints.
- **[spatiotemporal-dp-al-ilqr-benchmark](https://github.com/VictorLiu0725/spatiotemporal-dp-al-ilqr-benchmark)** — Hierarchical 3D Spatiotemporal DP + exact Rockafellar-Wets Augmented Lagrangian iLQR across C++17, Python, and MATLAB.
- **[vehicle-dynamics-tube-mpc-cpp17](https://github.com/VictorLiu0725/vehicle-dynamics-tube-mpc-cpp17)** — 4-state lateral dynamic bicycle MPC and robust Tube-MPC under low-grip wet roads and crosswinds.
- **[nmpc-al-sqp-quadrotor-vehicle](https://github.com/VictorLiu0725/nmpc-al-sqp-quadrotor-vehicle)** — Zero-external-solver single-shooting AL-SQP Nonlinear MPC for 2D quadrotor and autonomous vehicle obstacle avoidance.
- **[apollo-em-planner-eigen-fem](https://github.com/VictorLiu0725/apollo-em-planner-eigen-fem)** — Standalone Apollo EM Planner (SL + ST) and pure Eigen3 FEM reference-line smoother (~0.26 ms/solve).
- **[anti-carsickness-lattice-planner](https://github.com/VictorLiu0725/anti-carsickness-lattice-planner)** — Multi-lane dynamic lattice planner incorporating motion-sickness dose value (MSDV) comfort modeling.
