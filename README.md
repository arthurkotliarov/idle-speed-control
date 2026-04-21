# Idle Speed Control of a 2.5L SI Engine

**ETH Zurich — Engine Systems (151-0567-00) | Fall Semester 2025**

Model-based idle speed control system for a naturally-aspirated 2.5-liter 5-cylinder spark-ignited engine. The project covers the full design pipeline: nonlinear mean-value engine modeling, parameter identification, model linearization, and LQGI controller synthesis with Kalman observer.

---

## Overview

Modern SI engines run at low idle speeds (~700 RPM) to minimize fuel consumption, but this makes them vulnerable to stalling under sudden load disturbances. A fast idle speed control system (ISCS) is required to compensate.

This project implements a **MISO feedback controller** with two outputs:
- **Throttle plate angle** `u_α` — slow air path, acts over several engine cycles
- **Ignition retardation** `Δu_ζ` — fast path, acts within one engine segment

---

## Control Architecture

```
                        ┌─────────────────────────────┐
          ω_e,ref       │     ISCS (LQGI Controller)  │
    ─────►(+)──────────►│                             ├──► u_α      (throttle)
          │(-)          │   LQG + Plant Extension     ├──► Δu_ζ    (ignition)
          │             └─────────────────────────────┘
          │                          ▲
          │             ┌────────────┴────────────┐
          └─────────────┤     SI Engine Model     │
                        │  (nonlinear mean-value) │
                        └─────────────────────────┘
```

**Design pipeline:**
1. Nonlinear mean-value engine model (intake manifold, throttle, torque generation, inertia)
2. Parameter identification from test-bench measurements (least squares + `fminsearch`)
3. 4th-order Padé approximation of IPS and segment delays
4. Model normalization and linearization via `linmod`
5. Plant extension with integrator on throttle channel (zero steady-state error)
6. LQR state feedback gain design
7. Kalman observer design (LQG)
8. Tustin discretization at `Ts = 1ms`

---

## Repository Structure

```
idle-speed-control/
├── main.m                              # Main script — runs full pipeline
├── parameters.m                        # Engine parameters & identified values
├── engine_model.slx                    # Base nonlinear engine model
├── model_nonlinear.slx                 # Nonlinear model with steady-state readouts
├── model_normalized.slx                # Normalized nonlinear model (for linmod)
├── model_normalized_debug.slx          # Debug version of normalized model
├── model_compare_linear_nonlinear.slx  # Comparison: linear vs nonlinear model
├── model_compare_observer.slx          # Comparison: observer vs nonlinear model
├── model_controller_env.slx            # Full controller simulation environment
└── model_pade_test.slx                 # Padé approximation test bench
```

---

## Getting Started

**Requirements:** MATLAB + Simulink + Control System Toolbox

1. Clone the repo
2. Open MATLAB and navigate to the project folder
3. Provide your own measurement data `.mat` file with the following structure:
   ```
   meas.time
   meas.u_alpha.signals.values
   meas.omega_e.signals.values
   meas.p_m.signals.values
   ```
4. Update the `load()` call in `main.m` to point to your data file
5. Run `main.m` — the full pipeline executes in one script

---

## Key Results

- Full nonlinear mean-value model validated against test-bench data
- Linearized state-space model: 10 states, 2 inputs, 1 output
- LQGI controller achieving zero steady-state error under load disturbances
- Observer poles placed ~3× faster than closed-loop system poles
- Discretized controller validated in simulation with Tustin emulation

---

## Identified Parameters

| Parameter | Description | Value |
|---|---|---|
| `V_m` | Intake manifold volume | 7.70 × 10⁻³ m³ |
| `α₀`, `α₁` | Throttle area coefficients | identified via LS |
| `γ₀`, `γ₁` | Volumetric efficiency coefficients | identified via LS |
| `η₀`, `η₁` | Thermodynamic efficiency | identified via fminsearch |
| `β₀` | Engine friction (constant) | identified via fminsearch |
| `Θ_e` | Engine inertia | 0.2 kg·m² |

---

*ETH Zurich — Institute for Dynamic Systems and Control (IDSC)*
*Supervisor: Prof. Dr. Christopher Onder*
