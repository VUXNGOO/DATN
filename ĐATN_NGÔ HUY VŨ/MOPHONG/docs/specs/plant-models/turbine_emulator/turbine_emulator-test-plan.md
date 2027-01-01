# Turbine Emulator — Validation & Test Plan

## 1. Three-Stage Validation Strategy
| Stage | Scope | Inputs | Pass Criteria |
|---|---|---|---|
| **Stage 0 (Unit)** | `MPPT.mexw64`, `Torque_loss_compensation.mexw64` | 4 P&O quadrants, `P_prev=0`, OOB `(w, Te)` | Exact sign table (Table 2.1), finite outputs, `K ∈ [1.0187, 2.4606]`, `T_L == Te/K` |
| **Stage 1 (Subsystem Open-Loop)** | `Turbine` (`blk_11`) | `Vm = 7, 8, 9 m/s`, sweep `ω_tur ∈ [10, 60] rad/s` | `Cp_max = 0.1541 ± 0.001` at `λ = 1.10 ± 0.03`, `Pm_max(8) = 48.24 ± 0.5 W` (matches Fig. 4.1 & 3.8) |
| **Stage 2 (Integrated Open-Loop)** | Motor I + Motor II + Boost (fixed `D`) | `D ∈ {0.3, 0.5, 0.711, 0.9}`, `w_ref = 650 rad/s` | `Pout ≤ Pm2 ≤ Pm1`; peak `Pout` near `D = 0.711`; complementary H-bridge gates; zero sawtooth drift (`|mean| < 0.005`) |
| **Stage 3a (Closed-Loop `SC2`)** | Full model, `Wind_Case = 1` (`8 m/s`) | `StopTime = 10 s` | `t ∈ [0.3,0.49]`: `w_m = 400 ± 15 rad/s`; `t ∈ [5,10]`: `w_m ∈ [680, 790] rad/s`, `Cp ≥ 0.148`, `Pm ∈ [45, 49] W`, `K_lut ∈ [1.05, 1.40]` (matches Fig. 4.2) |
| **Stage 3b (Closed-Loop `SC3`)** | Full model, `Wind_Case = 2` (`8→9→8.5 m/s`) | `StopTime = 10 s` | `Cp ≥ 0.148` across steady segments; `Pm` tracks `~48 W → ~65–68 W → ~56–58 W`; `w_m` tracks `~730 → ~860 → ~810 rad/s` (matches Fig. 4.3) |
| **Stage 3c (Robustness)** | Full model, `Wind_Case = 1` | `Manual Switch sw=0 vs sw=1` and `RelTol = 1e-4` | Both MPPT branches match (`|ΔCp| < 0.005`); solver tolerance sensitivity `< 1%` |

## 2. Gherkin Scenarios (`model_test` Target)
```gherkin
Feature: Savonius Turbine Aerodynamics
  Scenario: Peak Cp at nominal wind 8 m/s
    Given Vm is 8 and Rm is 0.24 and beta is 0
    When W ramps from 10 to 55 over 2 seconds
    Then max(Cp) is between 0.153 and 0.155
    And max(Pm) is between 47.5 and 49.0

Feature: Closed-Loop Turbine Emulator with MPPT
  Scenario: Fixed wind 8 m/s tracks MPP (Report Fig 4.2)
    Given Wind_Case is 1
    When simulation runs for 10 seconds
    Then mean(w_m) between 0.35 and 0.48 seconds is between 385 and 415
    And mean(Cp) between 6.0 and 10.0 seconds is greater than 0.148
    And mean(Pm) between 6.0 and 10.0 seconds is between 45.0 and 49.0
```
