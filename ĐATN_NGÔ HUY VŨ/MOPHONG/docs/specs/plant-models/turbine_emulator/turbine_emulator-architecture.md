# Turbine Emulator — Architecture Specification

## 1. Domain Decomposition
| Subsystem | Physics Domain | Role |
|---|---|---|
| `Wind_Profile` | Environment (`w`) | Selects fixed `8 m/s`, variable `8→9→8.5 m/s`, or `7 m/s` wind |
| `Turbine` (`blk_11`) | Aerodynamics | Computes `λ`, `Cp(λ)`, `Pm`, `Te` from `Rm, Vm, W, beta` |
| `Turbine_Dynamics` (`blk_896, blk_900`) | Virtual Mechanics | Integrates `(T_tur - Tur_Gear * T_load_comp) / Tur_J` with anti-windup clamp |
| `Speed Controller` & `Current Controller II` | Control | Cascaded PI speed/current loops with back-calculation anti-windup and `Ea` feedforward |
| `PWM1` + `Subsystem2` | Modulation | 10 kHz bipolar triangle comparison + complementary gate pair `[P1, P2]` |
| `Motor I` (`blk_366`) | Electromechanical + Power | 24 V MOSFET H-bridge driving PMDC 775 (`Torque TL` load input = `-Te_gen`) |
| `Motor II` (`blk_423`) | Electromechanical (Gen) | PMDC 775 (`Speed w` input = `w_m`), outputs `Te_gen < 0` and DC terminals `Vs+, Vs-` |
| `Boost Converter` (root) | Power Electronics | Step-up `L-IGBT-Diode-C` converter feeding `Load1 = 6 Ω` |
| `Loss_Compensation` (`blk_979`, `blk_975`) | Empirical Loss Model | 2-D LUT `K(w_m, |Te_gen|)` injecting bench mechanical loss; `S-Function Builder1` verified in parallel |
| `MPPT` (`blk_903`, `blk_969`) | Supervisory Control | 4-state P&O (`ΔP` and `ΔV` signs, div-by-zero guard) commanding Boost duty `D ∈ [0, 0.9]` |

## 2. Governing Equations
- **Aerodynamics:** `A = 2 * R * H`, `λ = clamp(R * ω_tur / Vm, 0.4, 1.75)`, `Cp = C1*(C2*(1/λ - 0.035) - C4)*exp(C5*(1/λ - 0.035)) + C6*λ`, `Pm = 0.5 * ρ * A * Vm^3 * Cp`, `Te = Pm / max(ω_tur, 0.1)`.
- **Virtual Gearbox & Shaft:** `ω_tur = ω_m / Tur_Gear`, `T_load_tur = Tur_Gear * (Mot_Kt * Ia_1 * K(ω_m, |Te_gen|))`, `dω_tur/dt = (Te - T_load_tur) / Tur_J`.
- **PMDC Machines:** `Va = Ra*Ia + La*dIa/dt + Ke*ω_m`, `Te_m = Kt*Ia`, `Ke = Kt = 0.010189` (SI identity).
  - Sign convention: Motor I runs forward (`ω_m > 0`, `Ia_1 > 0`); Motor II generates (`Ia_2 < 0`, `Te_gen < 0`); Motor I load port applies `T_Load = -Te_gen > 0`.
  - LUT input takes `|Te_gen|` (positive magnitude matching `Lut_Tebp ∈ [0.02, 0.16]`).
- **Boost Steady State (CCM):** `R_in = R_load * (1 - D)^2`, `I_L ≈ Ea_2 / (Ra + R_in)`, `V_out ≈ (Ea_2 - Ra*I_L) / (1 - D)`.

## 3. Nonlinearities, Constraints & Numerical Considerations
- **Switching stiffness:** Specialized Power Systems (`powergui`) in `Discrete` TBE mode at `Bst_Ts = 1e-6 s`.
- **PWM resolution constraint:** `Bst_Fsw * Bst_Ts = 0.02` (`2%` duty step) strictly finer than `Mppt_Step = 0.03` (`3%`).
- **Sawtooth drift elimination:** Replacing unreset continuous `Integrator` in `PWM1/Sawtooth` with periodic discrete triangle eliminates secular DC offset drift and excess variable-step zero-crossings.
- **Anti-windup & clamping:** Clamped `Integrator` on virtual turbine prevents negative reference excursion before `t = 0.5 s`; `Torque_loss_compensation_wrapper.c` clamps `(w, Te)` to `[200, 1300] × [0.02, 0.16]` to eliminate out-of-bounds array reads.
- **Algebraic loops:** `DirectFeedThrough = 1` on S-Functions is broken by the discrete `1e-4 s` sample time and `Mean` averaging block.

## 4. Parameter Management
All tunable parameters reside in `data/turbine_params.sldd` (`Design Data`), created deterministically by `scripts/create_params_dd.m` and resolved by filename via `TurbineEmulator.prj` path.
