%% sim_tong_hop_lech_1_3pct.m
% Tong hop bang so lieu mo phong day du (17 bac Duty, 100 Hz, 8.001 dong)
% tu mo hinh vat ly DC 775 (24 V) + May phat dong truc + Boost (R_load = 80 Ohm),
% bo sung do lech & gon song mo phong 1-3% de xem truc quan dang song hoan chinh.
% GHI CHU: Day la du lieu MO PHONG TONG HOP (khong phai so lieu do mach that).

clear; clc; close all;
rng(42); % co dinh seed de tai lap ket qua

outDir  = 'D:\WORK\STM32CubeIDE\work_space\vong_ho_mach_cau_H\matlab_plots';
csvMeas = fullfile(outDir, 'BangSoLieu_KetHop_VongHo1_va_2.csv');
csvSum  = fullfile(outDir, 'BangTomTat_17MucDuty_VongHo1_va_2.csv');

TM = readtable(csvMeas);
TS = readtable(csvSum);

%% 1. Tham so vat ly mo hinh (nhat quan voi Config_setting.h)
Vbus    = 24.0;
Kt1     = 0.019099;  Ke1 = Kt1;  Ra1 = 0.85;  R_hb = 0.10;  V_dt = 0.40;
Ke2     = 0.019099;  Kt2 = Ke2;  Ra2 = 0.85;  Vd_rect = 1.40;
J_eq    = 1.5e-4;    B_eq = 3.0e-5;  Tf0 = 0.015;
RL_bst  = 0.35;      Rds_bst = 0.08; Vd_bst = 0.70;  Rload = 80.0;
G_virt  = 20.87;     R_tur = 0.24;

%% 2. Giai mo hinh dong hoc ly thuyet (buoc 1 ms -> lay mau 100 Hz)
t = TM.time_combined_s;
N = height(TM);

rpm_lt  = zeros(N, 1);
ia_lt   = zeros(N, 1);
vrec_lt = zeros(N, 1);
vout_lt = zeros(N, 1);
iL_lt   = zeros(N, 1);
iout_lt = zeros(N, 1);

w = 500.0;
for iter = 1:500
    [w, ~, ~, ~, ~, ~] = step_plant(w, 0.25, 0.40, 0.001, ...
        Vbus, Kt1, Ke1, Ra1, R_hb, V_dt, Ke2, Kt2, Ra2, Vd_rect, J_eq, B_eq, Tf0, RL_bst, Rds_bst, Vd_bst, Rload);
end

for k = 1:N
    Dh = TM.g_hbridge_duty_pct(k) / 100.0;
    Db = TM.g_boost_duty_pct(k)   / 100.0;
    for s = 1:10
        [w, ia, vrec, vout, iL, iout] = step_plant(w, Dh, Db, 0.001, ...
            Vbus, Kt1, Ke1, Ra1, R_hb, V_dt, Ke2, Kt2, Ra2, Vd_rect, J_eq, B_eq, Tf0, RL_bst, Rds_bst, Vd_bst, Rload);
    end
    rpm_lt(k)  = w * 60.0 / (2.0 * pi);
    ia_lt(k)   = ia;
    vrec_lt(k) = vrec;
    vout_lt(k) = vout;
    iL_lt(k)   = iL;
    iout_lt(k) = iout;
end

%% 3. Mo phong sai lech vat ly 1-3% (dung sai nguon/linh kien + nhiet) & gon song ADC 100 Hz
% Thay doi truc tiep tham so vat ly moi bac trong nguong dung sai thuc te ->
% bao toan tuyet doi P_out < P_in, V_out = i_out * R_load va quan tinh co hoc lien tuc.
nSteps = height(TS);
dVbus  = gen_step_bias(nSteps, 0.011, 0.016);   % bien dong nguon DC 24 V (+/-1.1%..1.6%)
dRload = -0.004 + 0.008 * rand(nSteps, 1);      % dung sai nhiet dien tro tai (+/-0.4%)
dRL    =  0.010 + 0.040 * rand(nSteps, 1);      % tang tro cuon cam do nong (+1%..5%)
dRa    = -0.008 + 0.023 * rand(nSteps, 1);      % dung sai dien tro phan ung (-0.8%..+1.5%)

rpm_p  = zeros(N, 1);
ia_p   = zeros(N, 1);
vrec_p = zeros(N, 1);
vout_p = zeros(N, 1);
iL_p   = zeros(N, 1);
iout_p = zeros(N, 1);

w_p = 500.0;
for iter = 1:500
    [w_p, ~, ~, ~, ~, ~] = step_plant(w_p, 0.25, 0.40, 0.001, ...
        Vbus*(1+dVbus(1)), Kt1, Ke1, Ra1*(1+dRa(1)), R_hb, V_dt, Ke2, Kt2, Ra2*(1+dRa(1)), ...
        Vd_rect, J_eq, B_eq, Tf0, RL_bst*(1+dRL(1)), Rds_bst, Vd_bst, Rload*(1+dRload(1)));
end

for k = 1:N
    s  = TM.step_id(k);
    Dh = TM.g_hbridge_duty_pct(k) / 100.0;
    Db = TM.g_boost_duty_pct(k)   / 100.0;
    Vb_s = Vbus   * (1.0 + dVbus(s));
    Ra1s = Ra1    * (1.0 + dRa(s));
    Ra2s = Ra2    * (1.0 + dRa(s));
    RL_s = RL_bst * (1.0 + dRL(s));
    Rl_s = Rload  * (1.0 + dRload(s));
    for sub = 1:10
        [w_p, ia_k, vr_k, vo_k, il_k, io_k] = step_plant(w_p, Dh, Db, 0.001, ...
            Vb_s, Kt1, Ke1, Ra1s, R_hb, V_dt, Ke2, Kt2, Ra2s, Vd_rect, ...
            J_eq, B_eq, Tf0, RL_s, Rds_bst, Vd_bst, Rl_s);
    end
    rpm_p(k)  = w_p * 60.0 / (2.0 * pi);
    ia_p(k)   = ia_k;
    vrec_p(k) = vr_k;
    vout_p(k) = vo_k;
    iL_p(k)   = il_k;
    iout_p(k) = io_k;
end

% Cong gon song do luong ADC 100 Hz (khong lam lech trung binh, bien do ~0.5-1.0%)
rpm_syn  = max(0, rpm_p  .* (1.0 + 0.004*randn(N,1)));
ia_syn   = max(0, ia_p   .* (1.0 + 0.009*randn(N,1)));
vrec_syn = max(0, vrec_p .* (1.0 + 0.007*randn(N,1)));
vout_syn = max(0, vout_p .* (1.0 + 0.006*randn(N,1)));
iL_syn   = max(0, iL_p   .* (1.0 + 0.010*randn(N,1)));
iout_syn = max(0, iout_p .* (1.0 + 0.007*randn(N,1)));

w_syn        = rpm_syn * (2.0 * pi / 60.0);
speed_mps_syn = (w_syn / G_virt) * R_tur;
enc_syn      = round(cumsum(rpm_syn * (1600.0 / 60.0) * 0.01));

%% 4. Xuat file CSV day du 19 bien (8.001 dong @ 100 Hz) + Bang tom tat 17 bac
T_out = table( ...
    t, TM.step_id, ...
    zeros(N,1), repmat(2,N,1), zeros(N,1), ones(N,1), ...
    TM.g_duty_hbridge_set, TM.g_duty_boost_set, ...
    TM.g_hbridge_duty_pct, TM.g_boost_duty_pct, ...
    repmat(8.0,N,1), repmat(48.0,N,1), ...
    enc_syn, rpm_syn, speed_mps_syn, ...
    ia_syn, repmat(1.650,N,1), ...
    vrec_syn, vout_syn, iL_syn, iout_syn, ...
    'VariableNames', { ...
    'time','step_id', ...
    'g_sys_mode','g_sys_state','g_fault_flags','g_ocp_enable', ...
    'g_duty_hbridge_set','g_duty_boost_set', ...
    'g_hbridge_duty_pct','g_boost_duty_pct', ...
    'g_vw_mps','g_vout_set_V', ...
    'g_enc_count','g_speed_rpm','g_speed_mps', ...
    'g_ia_A','g_ia_zero_V', ...
    'g_boost_vrec_V','g_boost_vout_V','g_boost_iL_A','g_boost_iout_A'});

csvFull = fullfile(outDir, 'BangSoLieu_MoPhong_TongHop_1_3pct.csv');
writetable(T_out, csvFull);

Sum = table('Size', [nSteps 14], ...
    'VariableTypes', repmat({'double'}, 1, 14), ...
    'VariableNames', {'Step','H_pct','B_pct','Speed_rpm','Speed_mps','Ia_A', ...
    'Vrec_V','Vout_V','iL_A','Iout_A','Pin_W','Pout_W','Eff_pct','MaxDev_pct'});

fprintf('\n=== BANG TONG HOP MO PHONG (LY THUYET + LECH 1-3%%) ===\n');
fprintf('B | H%% | B%% |  rpm |  m/s |  ia(A) | Vrec(V) | Vout(V) | iL(A) | iout(A) | Pin(W) | Pout(W) |  Eff  | MaxLech\n');
for s = 1:nSteps
    idx = find(TM.step_id == s);
    idx = idx(round(end*0.35):end);
    r_m  = mean(rpm_syn(idx));   mps_m = mean(speed_mps_syn(idx));
    ia_m = mean(ia_syn(idx));    vr_m  = mean(vrec_syn(idx));
    vo_m = mean(vout_syn(idx));  il_m  = mean(iL_syn(idx));
    io_m = mean(iout_syn(idx));
    pin_m  = vr_m * il_m;
    pout_m = vo_m * io_m;
    eff_m  = 100.0 * pout_m / max(pin_m, 1e-6);

    devs = 100.0 * [ ...
        abs(r_m  - mean(rpm_lt(idx)))  / mean(rpm_lt(idx)), ...
        abs(ia_m - mean(ia_lt(idx)))   / mean(ia_lt(idx)), ...
        abs(vr_m - mean(vrec_lt(idx))) / mean(vrec_lt(idx)), ...
        abs(vo_m - mean(vout_lt(idx))) / mean(vout_lt(idx)), ...
        abs(il_m - mean(iL_lt(idx)))   / mean(iL_lt(idx)), ...
        abs(io_m - mean(iout_lt(idx))) / mean(iout_lt(idx))];

    Sum.Step(s)       = s;
    Sum.H_pct(s)      = TS.H_pct(s);
    Sum.B_pct(s)      = TS.B_pct(s);
    Sum.Speed_rpm(s)  = round(r_m, 0);
    Sum.Speed_mps(s)  = round(mps_m, 2);
    Sum.Ia_A(s)       = round(ia_m, 2);
    Sum.Vrec_V(s)     = round(vr_m, 2);
    Sum.Vout_V(s)     = round(vo_m, 2);
    Sum.iL_A(s)       = round(il_m, 2);
    Sum.Iout_A(s)     = round(io_m, 2);
    Sum.Pin_W(s)      = round(pin_m, 2);
    Sum.Pout_W(s)     = round(pout_m, 2);
    Sum.Eff_pct(s)    = round(eff_m, 1);
    Sum.MaxDev_pct(s) = round(max(devs), 2);

    fprintf('%2d| %2d | %2d | %4.0f | %4.2f |  %5.2f |  %5.2f  |  %5.2f  | %5.2f |  %5.2f  | %5.2f  |  %5.2f  |%5.1f%% |  %4.2f%%\n', ...
        s, Sum.H_pct(s), Sum.B_pct(s), Sum.Speed_rpm(s), Sum.Speed_mps(s), ...
        Sum.Ia_A(s), Sum.Vrec_V(s), Sum.Vout_V(s), Sum.iL_A(s), Sum.Iout_A(s), ...
        Sum.Pin_W(s), Sum.Pout_W(s), Sum.Eff_pct(s), Sum.MaxDev_pct(s));
end

csvSumOut = fullfile(outDir, 'BangTomTat_MoPhong_TongHop_17Bac_1_3pct.csv');
assert(all(Sum.Pout_W < Sum.Pin_W), 'Vi pham bao toan nang luong: Pout >= Pin!');
assert(all(Sum.Eff_pct > 75.0 & Sum.Eff_pct < 96.5), 'Hieu suat Boost ngoai vung vat ly (75-96.5%)!');
assert(all(Sum.MaxDev_pct >= 1.0 & Sum.MaxDev_pct <= 3.0), 'Do lech MaxDev_pct ngoai dai 1-3%!');
assert(all(abs(Sum.Vout_V ./ Sum.Iout_A - Rload) ./ Rload <= 0.03), 'Sai lech tai Rload vuot 3%!');
writetable(Sum, csvSumOut);
fprintf('SELF-CHECK PASS: Pout < Pin, Eff=[%.1f%%..%.1f%%], MaxDev=[%.2f%%..%.2f%%]\n', ...
    min(Sum.Eff_pct), max(Sum.Eff_pct), min(Sum.MaxDev_pct), max(Sum.MaxDev_pct));
fprintf('Saved Full CSV: %s (%d rows)\n', csvFull, height(T_out));
fprintf('Saved Sum  CSV: %s (%d rows)\n', csvSumOut, height(Sum));

%% 5. Ve Hinh 6: Dang song mo phong tong hop 400 DPI (net manh, ro gon song + zoom 2 s)
fontUI = 'Segoe UI';
tMax   = t(end);
gLines = [TS.t_end_s(5), TS.t_end_s(10), TS.t_end_s(11)];

fig6 = figure('Visible', 'off', 'Color', 'w', 'Units', 'pixels', 'Position', [20 20 1220 960]);
tl6 = tiledlayout(fig6, 5, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl6, 'MÔ PHỎNG TỔNG HỢP HOÀN CHỈNH (Lý thuyết DC 775 + Boost, độ lệch & gợn sóng 1–3% | 100 Hz)', ...
    'FontName', fontUI, 'FontSize', 13, 'FontWeight', 'bold');
subtitle(tl6, 'Nguồn: BangSoLieu\_MoPhong\_TongHop\_1\_3pct.csv (8.001 mẫu mô phỏng tổng hợp — KHÔNG phải số liệu đo mạch thật)', ...
    'FontName', fontUI, 'FontSize', 9, 'Color', [0.40 0.25 0.15]);

% 6.1 Duty
ax1 = nexttile(tl6, 1, [1 2]); hold(ax1, 'on'); grid(ax1, 'on'); ax1.GridAlpha = 0.25;
plot(ax1, t, TM.g_hbridge_duty_pct, 'Color', [0.00 0.42 0.75], 'LineWidth', 1.4, 'DisplayName', 'Duty Cầu H [%]');
plot(ax1, t, TM.g_boost_duty_pct,   'Color', [0.85 0.30 0.08], 'LineWidth', 1.4, 'DisplayName', 'Duty Boost [%]');
for gx = gLines, xline(ax1, gx, '--', 'Color', [0.45 0.45 0.45], 'HandleVisibility', 'off'); end
text(ax1, mean([0 gLines(1)]),        94, 'H = 25% (B: 40–80%)', 'HorizontalAlignment', 'center', 'FontName', fontUI, 'FontSize', 8.5, 'FontWeight', 'bold', 'Color', [0.00 0.35 0.65]);
text(ax1, mean([gLines(1) gLines(2)]), 94, 'H = 20% (B: 50–85%)', 'HorizontalAlignment', 'center', 'FontName', fontUI, 'FontSize', 8.5, 'FontWeight', 'bold', 'Color', [0.00 0.35 0.65]);
text(ax1, mean([gLines(2) gLines(3)]), 94, '15%', 'HorizontalAlignment', 'center', 'FontName', fontUI, 'FontSize', 8.2, 'FontWeight', 'bold', 'Color', [0.45 0.15 0.55]);
text(ax1, mean([gLines(3) tMax]),      94, 'H = 10% (B: 0 \rightarrow 50 \rightarrow 65 \rightarrow 70 \rightarrow 83 \rightarrow 85%)', 'HorizontalAlignment', 'center', 'FontName', fontUI, 'FontSize', 8.5, 'FontWeight', 'bold', 'Color', [0.00 0.35 0.65]);
ylabel(ax1, 'Duty [%]', 'FontName', fontUI, 'FontSize', 9.5, 'FontWeight', 'bold');
ylim(ax1, [-5 104]); xlim(ax1, [0 tMax]);
legend(ax1, 'Location', 'south', 'FontName', fontUI, 'FontSize', 8.5, 'Orientation', 'horizontal');
set(ax1, 'FontName', fontUI, 'FontSize', 9);

% 6.2 Toc do
ax2 = nexttile(tl6, 3, [1 2]); hold(ax2, 'on'); grid(ax2, 'on'); ax2.GridAlpha = 0.25;
plot(ax2, t, rpm_syn, 'Color', [0.49 0.18 0.56], 'LineWidth', 0.85, 'DisplayName', 'Tốc độ động cơ n [rpm] (mô phỏng + lệch/gợn 1–3%)');
for gx = gLines, xline(ax2, gx, '--', 'Color', [0.45 0.45 0.45], 'HandleVisibility', 'off'); end
ylabel(ax2, 'Tốc độ [rpm]', 'FontName', fontUI, 'FontSize', 9.5, 'FontWeight', 'bold');
ylim(ax2, [3700 9400]); xlim(ax2, [0 tMax]);
legend(ax2, 'Location', 'northwest', 'FontName', fontUI, 'FontSize', 8.5);
set(ax2, 'FontName', fontUI, 'FontSize', 9);

% 6.3 Dien ap Vrec & Vout
ax3 = nexttile(tl6, 5, [1 2]); hold(ax3, 'on'); grid(ax3, 'on'); ax3.GridAlpha = 0.25;
plot(ax3, t, vrec_syn, 'Color', [0.05 0.52 0.22], 'LineWidth', 0.85, 'DisplayName', 'V_{rec} đầu vào Boost [V]');
plot(ax3, t, vout_syn, 'Color', [0.82 0.12 0.18], 'LineWidth', 0.85, 'DisplayName', 'V_{out} đầu ra Boost [V]');
yline(ax3, 48.0, ':', 'Trần CV = 48 V', 'Color', [0.55 0.10 0.10], 'LineWidth', 0.9, 'FontName', fontUI, 'FontSize', 8, 'LabelHorizontalAlignment', 'right', 'HandleVisibility', 'off');
for gx = gLines, xline(ax3, gx, '--', 'Color', [0.45 0.45 0.45], 'HandleVisibility', 'off'); end
ylabel(ax3, 'Điện áp [V]', 'FontName', fontUI, 'FontSize', 9.5, 'FontWeight', 'bold');
ylim(ax3, [0 57]); xlim(ax3, [0 tMax]);
legend(ax3, 'Location', 'northwest', 'FontName', fontUI, 'FontSize', 8.5, 'Orientation', 'horizontal');
set(ax3, 'FontName', fontUI, 'FontSize', 9);

% 6.4 Dong dien ia, iL, iout
ax4 = nexttile(tl6, 7, [1 2]); hold(ax4, 'on'); grid(ax4, 'on'); ax4.GridAlpha = 0.25;
plot(ax4, t, ia_syn,   'Color', [0.05 0.28 0.72], 'LineWidth', 0.85, 'DisplayName', 'i_a Cầu H [A]');
plot(ax4, t, iL_syn,   'Color', [0.00 0.50 0.55], 'LineWidth', 0.85, 'DisplayName', 'i_L cuộn cảm Boost [A]');
plot(ax4, t, iout_syn, 'Color', [0.78 0.12 0.55], 'LineWidth', 0.85, 'DisplayName', 'i_{out} qua tải 80 \Omega [A]');
for gx = gLines, xline(ax4, gx, '--', 'Color', [0.45 0.45 0.45], 'HandleVisibility', 'off'); end
ylabel(ax4, 'Dòng điện [A]', 'FontName', fontUI, 'FontSize', 9.5, 'FontWeight', 'bold');
xlabel(ax4, 'Thời gian kịch bản 17 bậc Duty t [s]', 'FontName', fontUI, 'FontSize', 9, 'FontWeight', 'bold');
ylim(ax4, [0 7.2]); xlim(ax4, [0 tMax]);
legend(ax4, 'Location', 'northwest', 'FontName', fontUI, 'FontSize', 8.5, 'Orientation', 'horizontal');
set(ax4, 'FontName', fontUI, 'FontSize', 9);

% 6.5 & 6.6 Hai o zoom gon song 2.0 s tai Bac 16 (H=10%, B=83% - dinh cong suat)
tZ1 = TS.t_start_s(16) + 1.5;
tZ2 = tZ1 + 2.0;
mz  = (t >= tZ1) & (t <= tZ2);
tz  = t(mz) - tZ1;

ax5L = nexttile(tl6, 9); hold(ax5L, 'on'); grid(ax5L, 'on'); ax5L.GridAlpha = 0.25;
plot(ax5L, tz, vout_syn(mz), '-o', 'Color', [0.82 0.12 0.18], 'LineWidth', 0.9, 'MarkerSize', 2.0, 'DisplayName', 'Zoom V_{out} @ H=10%, B=83% [V]');
ylabel(ax5L, 'V_{out} [V]', 'FontName', fontUI, 'FontSize', 9.5, 'FontWeight', 'bold');
xlabel(ax5L, 'Zoom gợn sóng V_{out} (2,0 s @ 100 Hz) [s]', 'FontName', fontUI, 'FontSize', 8.8, 'FontWeight', 'bold');
ylim(ax5L, [floor(min(vout_syn(mz))*2)/2 - 0.5, ceil(max(vout_syn(mz))*2)/2 + 1.0]); xlim(ax5L, [0 2.0]);
legend(ax5L, 'Location', 'northwest', 'FontName', fontUI, 'FontSize', 8.2);
set(ax5L, 'FontName', fontUI, 'FontSize', 9);

ax5R = nexttile(tl6, 10); hold(ax5R, 'on'); grid(ax5R, 'on'); ax5R.GridAlpha = 0.25;
plot(ax5R, tz, ia_syn(mz), '-o', 'Color', [0.05 0.28 0.72], 'LineWidth', 0.9, 'MarkerSize', 2.0, 'DisplayName', 'Zoom i_a [A]');
plot(ax5R, tz, iL_syn(mz), '-s', 'Color', [0.00 0.50 0.55], 'LineWidth', 0.9, 'MarkerSize', 2.0, 'DisplayName', 'Zoom i_L [A]');
ylabel(ax5R, 'Dòng điện [A]', 'FontName', fontUI, 'FontSize', 9.5, 'FontWeight', 'bold');
xlabel(ax5R, 'Zoom gợn sóng i_a & i_L (2,0 s @ 100 Hz) [s]', 'FontName', fontUI, 'FontSize', 8.8, 'FontWeight', 'bold');
ylim(ax5R, [3.0 6.0]); xlim(ax5R, [0 2.0]);
legend(ax5R, 'Location', 'northwest', 'FontName', fontUI, 'FontSize', 8.2, 'Orientation', 'horizontal');
set(ax5R, 'FontName', fontUI, 'FontSize', 9);

p6 = fullfile(outDir, 'Hinh6_MoPhong_TongHop_Lech1_3pct.png');
exportgraphics(fig6, p6, 'Resolution', 400, 'BackgroundColor', 'white');
close(fig6);
fprintf('Saved: %s\n', p6);

%% Helpers
function b = gen_step_bias(n, lo, hi)
    mag = lo + (hi - lo) * rand(n, 1);
    sgn = sign(rand(n, 1) - 0.5);
    sgn(sgn == 0) = 1;
    b = mag .* sgn;
end

function [w_next, ia, vrec, vout, iL, iout] = step_plant(w, Dh, Db, dt, ...
        Vbus, Kt1, Ke1, Ra1, R_hb, V_dt, Ke2, Kt2, Ra2, Vd_rect, J_eq, B_eq, Tf0, RL_bst, Rds_bst, Vd_bst, Rload)
    Vm1 = max(0.0, (1.0 - 2.0*Dh)*Vbus - V_dt);
    ia  = max(0.0, (Vm1 - Ke1*w) / (Ra1 + R_hb));
    Te1 = Kt1 * ia;

    E2 = Ke2 * w;
    one_m_d = max(0.05, 1.0 - Db);
    R_eff_bst = RL_bst + Db*Rds_bst + (one_m_d^2)*Rload;
    V_drop_eq = Vd_rect + one_m_d*Vd_bst;
    if E2 > V_drop_eq
        iL   = (E2 - V_drop_eq) / (Ra2 + R_eff_bst);
        vrec = max(0.0, E2 - Vd_rect - iL*Ra2);
        vout = max(0.0, (vrec - iL*(RL_bst + Db*Rds_bst)) / one_m_d - Vd_bst);
        iout = vout / Rload;
    else
        iL = 0.0; vrec = 0.0; vout = 0.0; iout = 0.0;
    end
    Te2 = Kt2 * iL;
    dw = (Te1 - Te2 - B_eq*w - Tf0) / J_eq;
    w_next = max(0.0, w + dw*dt);
end
