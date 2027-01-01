# Turbine Emulator — System Specification

## 1. Purpose & Scope
Closed-loop Model-in-the-Loop (MIL) plant + drive specification for the small-scale vertical-axis Savonius wind turbine emulator (`TurbineEmulator_SpeedControl.slx`) documented in:
- Phạm Thái Dương, *Thiết kế hệ thống giả lập tua bin gió trục đứng cỡ nhỏ*, HUST 2026 (`DATNKS_20252_PhamThaiDuong.docx`).
- Nguyễn Đình Khánh, *Mô hình hóa và giả lập hệ thống Turbine gió trục đứng cỡ nhỏ sử dụng động cơ DC*, HUST 2026 (`NguyenDinhKhanh_241787E_DATNKS_EE5201.docx`).

The bench uses two mechanically coupled DC 775 permanent-magnet machines: **Motor I** driven by a 24 V H-bridge emulates the scaled Savonius turbine dynamics, while **Motor II** acts as a DC generator feeding a Boost DC-DC converter and resistive load controlled by MPPT P&O.

## 2. Operating Scenarios
| ID | Scenario | Wind Profile `Vm` | Duration | Key Reference |
|---|---|---|---|---|
| `SC1` | Turbine open-loop curve | `7 m/s` constant, sweep `ω_tur` | `10 s` | Fig. 4.1, Fig. 3.8 |
| `SC2` | Fixed wind + MPPT | `8 m/s` constant; `w_start = 400 rad/s` (`0..0.5 s`); `D = 0.5` (`0..1 s`); MPPT active (`≥ 1 s`) | `10 s` | Fig. 4.2 / Fig. 6.1 |
| `SC3` | Variable wind + MPPT | `8 → 9 → 8.5 m/s` linear profile `[0, 2, 6, 10] s` | `10 s` | Fig. 4.3 / Fig. 6.2 |

## 3. Controller Interface Contract (`u / w / y / z`)
| Class | Signal | Type | Unit | Rate | Direction |
|---|---|---|---|---|---|
| **u** | `P1, P2` (H-bridge gate pair) | boolean | — | `10 kHz` / `Bst_Ts` | PWM1 + Subsystem2 → Motor I |
| **u** | `PWM` (Boost IGBT gate) | boolean | — | `Bst_Fsw` / `Bst_Ts` | PWM Generator1 → Boost |
| **w** | `Vm` (wind speed) | double | `m/s` | continuous | Wind_Profile → Turbine |
| **w** | `beta` (pitch angle) | double | `deg` | constant (`0`) | Constant1 → Turbine |
| **w** | `R_load` (load resistance) | double | `Ω` | constant (`6`) | Load1 |
| **y** | `w_m` (shaft speed) | double | `rad/s` | continuous | Motor I → Speed Ctrl, Turbine, LUT2D |
| **y** | `Ia` (Motor I armature current) | double | `A` | continuous | Motor I → Current Ctrl, Loss Comp |
| **y** | `Ea` (Motor I back-EMF est.) | double | `V` | continuous | Motor I (`Mot_Ke * w_m`) → Current Ctrl |
| **y** | `Te_gen` (Motor II torque) | double | `N·m` | continuous | Motor II → Motor I, `abs()` → LUT2D |
| **y** | `Vout, Pout` (Boost output) | double | `V`, `W` | `Mean_Freq` → `1e-4 s` | Boost → MPPT |
| **z** | `Pm, Te, Cp, K_lut, D_mppt, iL, Vrec, Prec` | double | SI | logged (`logsout`) | Truth / Verification |

## 4. Initialization, Operating Points & Rate Alignment
- Initial shaft speed `w0 = 0`; startup reference holds `Ctrl_WrefStart = 400 rad/s` for `0 ≤ t < 0.5 s` so `λ = 0.575`, `T_tur = 0.792 N·m > T_load`, avoiding low-speed stall (`200 rad/s` stalls at `167 rad/s`).
- Turbine integrator tracks `Ctrl_WrefStart / Tur_Gear` during `t < 0.5 s` and clamps to `[0, Ctrl_WrefMax / Tur_Gear]` (`≤ 1200 / 20.87 = 57.5 rad/s`) so `Switch1` transitions cleanly without negative-speed windup.
- Rate alignment: Power stage `Bst_Ts = 1e-6 s`, Boost PWM `Bst_Fsw = 20 kHz` (`50` samples/period ⇒ `2%` duty resolution `< 3%` MPPT step), H-bridge PWM `10 kHz`, MPPT S-Function `1e-4 s` (`500` ticks = `0.05 s` update).

## 5. Validation Evidence & Known Report Discrepancies
- Analytic MPP (`Tur_R = 0.24`, `Tur_H = 2.08`, `Tur_Rho = 1.225`, `Cp_max = 0.1541` at `λ = 1.10`):
  - `V = 8 m/s`: `ω_m_opt = 765.2 rad/s`, `Pm_max = 48.24 W` (Fig. 4.2 target: `~710–765 rad/s`, `~48 W`, `Cp ~0.15`).
  - `V = 9 m/s`: `ω_m_opt = 860.9 rad/s`, `Pm_max = 68.70 W` (Fig. 4.3 peak: `~65–68 W`).
  - `V = 8.5 m/s`: `ω_m_opt = 813.0 rad/s`, `Pm_max = 57.85 W`.
- Documented report inconsistencies reconciled in this spec:
  1. `Table 3.7` lists `Kic = 3170` (typo) while Eq. `(3.20)` yields `Ra * ω_cc = 1570.8`.
  2. `Table 3.7` lists `Kps = 4.38, Kis = 548.6` computed for single-motor `J = 7.1e-5`, whereas the Simulink Motor I has `J1 = 3 * 7.1e-5` → scaled consistently to `Kps = 13.14, Kis = 1650.6` for exact `ω_cs = ω_cc / 5`.
  3. Eq. `(3.11)` defines `TL = Te / K` for physical friction removal, while Fig. 3.17 multiplies lossless `Ia_M1 * Kt * K` to inject empirical mechanical loss into the turbine equation; both are kept consistent (`abs(Te_gen)` fed to LUT2D and clamped S-Function).
