# Bản sửa mô hình 2 động cơ mô phỏng tua bin gió (R2024a)

Mở `TurbineEmulator_SpeedControl_datn.slx` bằng MATLAB R2024a trong thư mục này.
Bản gốc được sao lưu tại `backup_original_20261228/` (phải mở bằng R2025a).

## 1. Các thay đổi so với bản gốc

1. **Máy phát mô phỏng (Motor II)** — thêm tham số trong dictionary:
   - `Mot2_Ra = 0.05 Ω`, `Mot2_La = 0.002 H` (giữ `Mot_Kt = Mot_Ke = 0.010189`),
     hằng số thời gian điện `La/Ra = 0.04 s` như cũ.
   - Nhờ đó tổn thất đồng nhỏ, công suất trên tải đạt ~91–92 % công suất khí động `Pm`.
2. **Bỏ bảng bù K(w_m,|Te|)** (`Lut_Ktable`) — thay bằng hằng số `Comp_K = 1`;
   `P_comp = Comp_K·(Pout + iL²·Ra + Vf·Iout)` = công suất cơ trên trục (bù tổn thất đồng + diode).
3. **MPPT mới** (`Bộ điều khiển MPPT P&O1/MATLAB Function3`):
   - P&O quyết định hướng D theo dấu của **ΔP và ΔVrec** (điện áp đầu vào boost):
     ΔP·ΔV > 0 → giảm D; ΔP·ΔV < 0 → tăng D; |ΔP| ≤ 1 %·P → giữ D.
   - Đầu vào điện áp MPPT nối với `Vrec` (From5 → GotoTag `Vrec`, log `Vrec_f`) thay cho Vout.
   - Lọc thông thấp bậc 1 trong chart: `tau_f = 0.05 s` cho P và Vrec.
   - `step_size = 0.02` (= 1 LSB PWM 4 kHz ở bước 5 µs), `t_start = 1.5 s`, `t_upd = 0.45 s`,
     `D_min = 0.10`, `D_max = 0.64`, `dP_rel = 0.010`.
4. **Dictionary** lưu theo định dạng R2024a.

## 2. Chọn kịch bản gió (mới)

**Double-click khối `Wind_Profile`** trên canvas gốc → hộp thoại hiện ra:

| `KichBanGio` | Kịch bản |
|---|---|
| 1 | Gió cố định 8 m/s (mặc định) |
| 2 | Gió biến thiên dạng ramp 8 → 9 → 8.5 m/s (mốc 0–2–6–10 s), sửa qua `T_ramp`, `V_ramp` |
| 3 | Gió cố định 7 m/s |
| 4 | **Gió thay đổi dạng bậc (step)**: 8 → 9 m/s tại t = 2 s; 9 → 7.5 tại t = 5 s; 7.5 → 9 tại t = 8 s; 9 → 8 tại t = 12 s, sửa qua `T_bac`, `V_bac` |

- `T_ramp`, `V_ramp`, `T_bac`, `V_bac` là các vector số gõ trực tiếp trong hộp thoại
  (cùng độ dài, thời gian tăng dần; muốn bậc tức thời thì dùng 2 mốc sát nhau, ví dụ 2 và 2.01).
- Mặc định mô hình để kịch bản 1 (8 m/s) — giống hành vi cũ. Chọn **4** → Run (StopTime = 10 s)
  để xem gió đổi 8 → 9 → 7.5 → 9; muốn xem đoạn trở về 8 m/s thì tăng StopTime lên 15 s.
- Chọn **2** → kịch bản ramp gốc (8 → 9 → 8.5).

## 3. Kết quả kiểm chứng

Gió cố định, xét tại t = 5 s:

| V (m/s) | w_m (rad/s) | D | Cp | Pout (W) | Pm (W) | Pout/Pm |
|---|---|---|---|---|---|---|
| 7 | 659.3 | 0.54 | 0.1540 | 29.35 | 32.30 | 0.909 |
| 8 | 768.1 | 0.56 | 0.1541 | 44.12 | 48.23 | 0.915 |
| 9 | 832.3 | 0.60 | 0.1535 | 62.53 | 68.44 | 0.914 |
| 12 | 1155.1 | 0.64 | 0.1540 | 149.3 | 162.8 | 0.917 |

Kịch bản 4 (bậc thang, 10 s): gió 8 → 9 (t=2 s) → 7.5 (t=5 s) → 9 (t=8 s);
MPPT bám theo (D: 0.56 → 0.60 → 0.56 → …), Cp ≥ 0.1437 trong suốt quá trình,
sau mỗi bậc tốc độ vọt ~12–14 % rồi hội tụ ~2–3 s, ổn định Cp = 0.1537–0.1541,
Pout/Pm ≈ 0.91–0.92.
Kịch bản 2 (ramp 8 → 9 → 8.5): bám MPP (Cp ≥ 0.147 lúc ramp), ổn định tuyệt đối từ t ≈ 11 s
(tại 8.5 m/s: w = 802.86 rad/s, D = 0.58, Cp = 0.1540, Pout/Pm = 0.915).
