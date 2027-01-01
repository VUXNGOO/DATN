# Turbine Emulator — Implementation Plan

## Build Sequence
1. **Phase 0 (Freeze & Backup):** Back up original `.slx`, `.c`, `.mexw64` to `backup/orig_2026_04_14/`. Create `TurbineEmulator.prj` with non-recursive project paths (`models`, `data`, `src`, `scripts`, `tests`, `reqs`) and cache folder `work/`.
2. **Phase 1 (Data Dictionary):** Run `scripts/create_params_dd.m` to generate `data/turbine_params.sldd` and bind `'turbine_params.sldd'` to `TurbineEmulator_SpeedControl.slx`.
3. **Phase 2 (Leaf C S-Functions):** Fix bounds clamping in `src/Torque_loss_compensation_wrapper.c` and 4-state `ΔP/ΔV` + div-by-zero guard in `src/MPPT_wrapper.c`. Rebuild MEX and pass `tests/test_sfunctions.m`.
4. **Phase 3 (Model Edits via `model_edit`):**
   - Remove unconnected `Pulse Generator`, `Step`, `PWM1/Scope1`.
   - Fix `Motor I/Gain5` & `Motor II/Gain5` to `Mot_Ke` (`0.010189`).
   - Parameterize `Speed Controller`, `Current Controller II`, `Motor I`, `Motor II`, `Turbine`, Boost `L/C/R`, `2-D Lookup Table`, `Mean1..5`.
   - Insert `Abs` before `LUT2D.u2` and `S-Function Builder1.u1` so negative `Te_gen` maps properly into `[0.02, 0.16]`.
   - Update `Constant3` → `Ctrl_WrefStart` (`400`), `HCD1` → `Ctrl_WrefMax` (`1200`), and replace free-running `Transfer Fcn3` with reset/clamped turbine speed integrator (`IC = Ctrl_WrefStart / Tur_Gear`, clamped `[0, Ctrl_WrefMax / Tur_Gear]`).
   - Replace `Constant2` with `Wind_Profile` subsystem (`Wind_Case = 1/2/3`).
   - Replace unreset `PWM1/Sawtooth` integrator with drift-free periodic triangle; set `PWM Generator1` to `1/Bst_Fsw` and `Bst_Ts`.
   - Update `MATLAB Function3` (`blk_910`) to identical 4-state `ΔP/ΔV` P&O.
5. **Phase 4 (Verify & Save):** `model_check` = 0 errors, `Update Diagram` = 0 errors, run 3-stage validation, draft `.slreqx` and `.mldatx`, save clean model.

## Master Parameter Table
| Symbol | Value | Unit | Source | Block Path |
|---|---|---|---|---|
| `Tur_R` | `0.24` | `m` | Table 3.1/3.2 | `root/Constant` |
| `Tur_H` | `2.08` | `m` | Table 3.1/3.2 | `Turbine/Gain2` (`2*Tur_H`) |
| `Tur_Rho` | `1.225` | `kg/m³` | Ch. 3.1 | `Turbine/Constant` |
| `Tur_J` | `0.01` | `kg·m²` | Model `blk_900` | `root/Turbine_Integrator` |
| `Tur_Gear` | `12000/575` | `—` | Report p. 29 (`20.87`) | `root/Gain`, `Gain5`, `Gain8` |
| `Mot_Ra`, `Mot_La` | `0.5`, `0.02` | `Ω`, `H` | Table 3.4/5.1 | `Motor I & II / DC Machine` |
| `Mot_Kt`, `Mot_Ke` | `0.010189` | `N·m/A`, `V·s/rad` | Table 3.4/5.1 | `DC Machine`, `Gain5`, `Gain1` |
| `Mot_J1`, `Mot_J2` | `3*7.1e-5`, `5*7.1e-5` | `kg·m²` | Table 3.4 + model | `Motor I & II / DC Machine` |
| `Ctrl_Kpc`, `Ctrl_Kic` | `62.8319`, `1570.8` | `V/A`, `V/(A·s)` | Eqs (3.19)–(3.20) | `Current Controller II` |
| `Ctrl_Kps`, `Ctrl_Kis` | `13.135`, `1650.6` | `A·s/rad`, `A/rad` | Eqs (3.27)–(3.28) (`J1`) | `Speed Controller` |
| `Ctrl_WrefStart` | `400` | `rad/s` | Figs 4.2, 4.3 | `root/Constant3` |
| `Ctrl_WrefMax` | `1200` | `rad/s` | Table 3.4 (`<1256`) | `Speed Controller/HCD1` |
| `Bst_L`, `Bst_C`, `Bst_R1` | `200e-6`, `2200e-6`, `6` | `H`, `F`, `Ω` | Report p. 31 + model | `Inductor`, `Capacitor1`, `Load1` |
| `Bst_Fsw`, `Bst_Ts` | `20000`, `1e-6` | `Hz`, `s` | Spec rate alignment | `PWM Generator1`, `powergui` |
| `Lut_Wbp`, `Lut_Tebp`, `Lut_Ktable` | `12×8` | `rad/s`, `N·m`, `—` | Table 3.6 | `root/2-D Lookup Table` |
