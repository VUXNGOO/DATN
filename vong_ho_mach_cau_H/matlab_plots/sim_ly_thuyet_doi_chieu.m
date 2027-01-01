%% sim_ly_thuyet_doi_chieu.m
% Mo phong vat ly thuan ly thuyet he dong truc DC 775 (Cau H 24 V) + May phat DC + Boost
% tren DUNG 17 bac Duty (0 -> 80 s) cua BangSoLieu_KetHop_VongHo1_va_2.csv
% de doi chieu truc tiep voi du lieu thuc do hien tai.
% LUU Y: Day la ket qua MO PHONG LY THUYET (khong tao nhieu gia lam du lieu do that).

clear; clc; close all;

outDir = 'D:\WORK\STM32CubeIDE\work_space\vong_ho_mach_cau_H\matlab_plots';
csvMeas = fullfile(outDir, 'BangSoLieu_KetHop_VongHo1_va_2.csv');
csvSum  = fullfile(outDir, 'BangTomTat_17MucDuty_VongHo1_va_2.csv');

TM = readtable(csvMeas);
TS = readtable(csvSum);

%% 1. Tham so vat ly he thong (nhat quan voi Config_setting.h)
Vbus    = 24.0;       % Nguon bus DC Cau H [V]
Kt1     = 0.019099;   % Hang so mo-men / SDD DC 775 (24 V / 1256.6 rad/s) [N.m/A]
Ke1     = Kt1;
Ra1     = 0.85;       % Noi tro phan ung DC 775 + choi than [Ohm]
R_hb    = 0.10;       % Dien tro 2 MOSFET Cau H + shunt + day [Ohm]
V_dt    = 0.40;       % Sut ap dead-time 0.8 us @ 10 kHz [V]

Ke2     = 0.019099;   % May phat DC II cung cap DC 775 [V/(rad/s)]
Kt2     = Ke2;
Ra2     = 0.85;       % Noi tro phan ung may phat DC II [Ohm]
Vd_rect = 1.40;       % Sut ap 2 diode cau chinh luu [V]

J_eq    = 1.5e-4;     % Mo-men quan tinh tuong duong 2 roto + khop noi [kg.m^2]
B_eq    = 3.0e-5;     % Ma sat nhot [N.m.s/rad]
Tf0     = 0.015;      % Ma sat kho choi than + o bi [N.m]

RL_bst  = 0.35;       % Dien tro cuon cam Boost [Ohm]
Rds_bst = 0.08;       % Rds(on) MOSFET Boost [Ohm]
Vd_bst  = 0.70;       % Sut ap diode xung Boost [V]
Rload   = 80.0;       % Tai thuan tro dau ra Boost [Ohm] (dat ~46-48 V o B=83%)

%% 2. Mo phong dong hoc theo thoi gian (tich phan Euler buoc dt_sim = 1 ms)
t_meas = TM.time_combined_s;
N = height(TM);

w_sim    = zeros(N, 1);
rpm_sim  = zeros(N, 1);
ia_sim   = zeros(N, 1);
vrec_sim = zeros(N, 1);
vout_sim = zeros(N, 1);
iL_sim   = zeros(N, 1);
iout_sim = zeros(N, 1);

% Khoi tao tai diem xac lap cua bac 1 (H=25%, B=40%)
w = 500.0;
for iter = 1:500
    [w, ~, ~, ~, ~, ~] = step_plant(w, 0.25, 0.40, 0.001, ...
        Vbus, Kt1, Ke1, Ra1, R_hb, V_dt, Ke2, Kt2, Ra2, Vd_rect, J_eq, B_eq, Tf0, RL_bst, Rds_bst, Vd_bst, Rload);
end

subSteps = 10; % 10 ms / 10 = 1 ms/buoc mo phong
for k = 1:N
    Dh = TM.g_hbridge_duty_pct(k) / 100.0;
    Db = TM.g_boost_duty_pct(k)   / 100.0;
    for s = 1:subSteps
        [w, ia, vrec, vout, iL, iout] = step_plant(w, Dh, Db, 0.001, ...
            Vbus, Kt1, Ke1, Ra1, R_hb, V_dt, Ke2, Kt2, Ra2, Vd_rect, J_eq, B_eq, Tf0, RL_bst, Rds_bst, Vd_bst, Rload);
    end
    w_sim(k)    = w;
    rpm_sim(k)  = w * 60.0 / (2.0 * pi);
    ia_sim(k)   = ia;
    vrec_sim(k) = vrec;
    vout_sim(k) = vout;
    iL_sim(k)   = iL;
    iout_sim(k) = iout;
end

%% 3. Xuat bang tong hop 17 bac: Ly thuyet day du vs Thuc do
nSteps = height(TS);
Comp = table('Size', [nSteps 14], ...
    'VariableTypes', repmat({'double'}, 1, 14), ...
    'VariableNames', {'Step','H_pct','B_pct', ...
    'LT_Speed_rpm','LT_Ia_A','LT_Vrec_V','LT_Vout_V','LT_iL_A','LT_Iout_A','LT_Pin_W','LT_Pout_W','LT_Eff_pct', ...
    'TD_Vrec_V','TD_iL_bu0A_A'});

fprintf('\n=== BANG SO SANH LY THUYET (MO HINH DC775+BOOST) VS THUC DO (17 BAC DUTY) ===\n');
fprintf('B | H%% | B%% | LT_rpm | LT_ia | LT_Vrec | LT_Vout | LT_iL | LT_Iout | LT_Pout |  Eff | TD_Vrec | TD_iL(bu0A)\n');
for s = 1:nSteps
    m = (TM.step_id == s);
    idx_ss = find(m);
    idx_ss = idx_ss(round(end*0.4):end); % lay phan xac lap
    vr_lt = mean(vrec_sim(idx_ss));
    vo_lt = mean(vout_sim(idx_ss));
    il_lt = mean(iL_sim(idx_ss));
    io_lt = mean(iout_sim(idx_ss));
    pin_lt  = vr_lt * il_lt;
    pout_lt = vo_lt * io_lt;
    eff_lt  = 100.0 * pout_lt / max(pin_lt, 1e-6);

    Comp.Step(s)         = s;
    Comp.H_pct(s)        = TS.H_pct(s);
    Comp.B_pct(s)        = TS.B_pct(s);
    Comp.LT_Speed_rpm(s) = round(mean(rpm_sim(idx_ss)), 0);
    Comp.LT_Ia_A(s)      = round(mean(ia_sim(idx_ss)), 2);
    Comp.LT_Vrec_V(s)    = round(vr_lt, 2);
    Comp.LT_Vout_V(s)    = round(vo_lt, 2);
    Comp.LT_iL_A(s)      = round(il_lt, 2);
    Comp.LT_Iout_A(s)    = round(io_lt, 2);
    Comp.LT_Pin_W(s)     = round(pin_lt, 2);
    Comp.LT_Pout_W(s)    = round(pout_lt, 2);
    Comp.LT_Eff_pct(s)   = round(eff_lt, 1);
    Comp.TD_Vrec_V(s)    = TS.Vrec_V(s);
    Comp.TD_iL_bu0A_A(s) = TS.iL_bu0A_A(s);

    fprintf('%2d| %2d | %2d |  %5.0f | %5.2f |  %5.2f  |  %5.2f  | %5.2f |  %5.2f  |  %5.2f  |%5.1f%%|  %5.2f  |   %5.2f\n', ...
        s, Comp.H_pct(s), Comp.B_pct(s), Comp.LT_Speed_rpm(s), Comp.LT_Ia_A(s), ...
        Comp.LT_Vrec_V(s), Comp.LT_Vout_V(s), Comp.LT_iL_A(s), Comp.LT_Iout_A(s), ...
        Comp.LT_Pout_W(s), Comp.LT_Eff_pct(s), Comp.TD_Vrec_V(s), Comp.TD_iL_bu0A_A(s));
end

csvComp = fullfile(outDir, 'BangSoSanh_LyThuyet_vs_ThucNghiem_17Bac.csv');
writetable(Comp, csvComp);
fprintf('Saved: %s\n', csvComp);

fontUI = 'Segoe UI';
tMax = t_meas(end);
gLines = [TS.t_end_s(5), TS.t_end_s(10), TS.t_end_s(11)];

%% =========== HINH 4: DANG SONG MO PHONG LY THUYET HOAN CHINH ===============
fig4 = figure('Visible', 'off', 'Color', 'w', 'Units', 'pixels', 'Position', [20 20 1200 860]);
tl4 = tiledlayout(fig4, 4, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl4, 'MÔ PHỎNG LÝ THUYẾT ĐỐI CHIẾU — 17 bậc Duty (DC 775 24 V + Boost, R_{load} = 80 \Omega)', ...
    'FontName', fontUI, 'FontSize', 12.5, 'FontWeight', 'bold');
subtitle(tl4, 'Ghi chú: Kết quả giải mô hình vật lý lý thuyết (không phải dữ liệu đo thực tế) dùng để đối chiếu hình dạng chuẩn với thực nghiệm', ...
    'FontName', fontUI, 'FontSize', 9, 'Color', [0.35 0.35 0.35]);

% 4.1 Duty
ax1 = nexttile(tl4); hold(ax1, 'on'); grid(ax1, 'on'); ax1.GridAlpha = 0.25;
plot(ax1, t_meas, TM.g_hbridge_duty_pct, 'Color', [0.00 0.42 0.75], 'LineWidth', 1.5, 'DisplayName', 'Duty Cầu H [%]');
plot(ax1, t_meas, TM.g_boost_duty_pct,   'Color', [0.85 0.30 0.08], 'LineWidth', 1.5, 'DisplayName', 'Duty Boost [%]');
for gx = gLines, xline(ax1, gx, '--', 'Color', [0.45 0.45 0.45], 'HandleVisibility', 'off'); end
text(ax1, mean([0 gLines(1)]),        94, 'H = 25%', 'HorizontalAlignment', 'center', 'FontName', fontUI, 'FontSize', 8.5, 'FontWeight', 'bold', 'Color', [0.00 0.35 0.65]);
text(ax1, mean([gLines(1) gLines(2)]), 94, 'H = 20%', 'HorizontalAlignment', 'center', 'FontName', fontUI, 'FontSize', 8.5, 'FontWeight', 'bold', 'Color', [0.00 0.35 0.65]);
text(ax1, mean([gLines(2) gLines(3)]), 94, '15%',     'HorizontalAlignment', 'center', 'FontName', fontUI, 'FontSize', 8.2, 'FontWeight', 'bold', 'Color', [0.45 0.15 0.55]);
text(ax1, mean([gLines(3) tMax]),      94, 'H = 10% (B: 0 \rightarrow 50 \rightarrow 65 \rightarrow 70 \rightarrow 83 \rightarrow 85%)', 'HorizontalAlignment', 'center', 'FontName', fontUI, 'FontSize', 8.5, 'FontWeight', 'bold', 'Color', [0.00 0.35 0.65]);
ylabel(ax1, 'Duty [%]', 'FontName', fontUI, 'FontSize', 9.5, 'FontWeight', 'bold');
ylim(ax1, [-5 103]); xlim(ax1, [0 tMax]);
legend(ax1, 'Location', 'south', 'FontName', fontUI, 'FontSize', 8.5, 'Orientation', 'horizontal');
set(ax1, 'FontName', fontUI, 'FontSize', 9);

% 4.2 Toc do ly thuyet
ax2 = nexttile(tl4); hold(ax2, 'on'); grid(ax2, 'on'); ax2.GridAlpha = 0.25;
plot(ax2, t_meas, rpm_sim, 'Color', [0.49 0.18 0.56], 'LineWidth', 1.6, 'DisplayName', 'Tốc độ lý thuyết n [rpm] (sụt dần khi Boost hút tải)');
for gx = gLines, xline(ax2, gx, '--', 'Color', [0.45 0.45 0.45], 'HandleVisibility', 'off'); end
ylabel(ax2, 'Tốc độ [rpm]', 'FontName', fontUI, 'FontSize', 9.5, 'FontWeight', 'bold');
ylim(ax2, [3500 9600]); xlim(ax2, [0 tMax]);
legend(ax2, 'Location', 'northwest', 'FontName', fontUI, 'FontSize', 8.5);
set(ax2, 'FontName', fontUI, 'FontSize', 9);

% 4.3 Dien ap ly thuyet
ax3 = nexttile(tl4); hold(ax3, 'on'); grid(ax3, 'on'); ax3.GridAlpha = 0.25;
plot(ax3, t_meas, vrec_sim, 'Color', [0.05 0.52 0.22], 'LineWidth', 1.6, 'DisplayName', 'V_{rec} lý thuyết sau chỉnh lưu [V]');
plot(ax3, t_meas, vout_sim, 'Color', [0.82 0.12 0.18], 'LineWidth', 1.6, 'DisplayName', 'V_{out} lý thuyết đầu ra Boost [V] (đạt ~46 V @ B=83%)');
yline(ax3, 48.0, ':', 'Trần CV = 48 V', 'Color', [0.55 0.10 0.10], 'LineWidth', 1.0, 'FontName', fontUI, 'FontSize', 8, 'LabelHorizontalAlignment', 'right', 'HandleVisibility', 'off');
for gx = gLines, xline(ax3, gx, '--', 'Color', [0.45 0.45 0.45], 'HandleVisibility', 'off'); end
ylabel(ax3, 'Điện áp [V]', 'FontName', fontUI, 'FontSize', 9.5, 'FontWeight', 'bold');
ylim(ax3, [0 58]); xlim(ax3, [0 tMax]);
legend(ax3, 'Location', 'northwest', 'FontName', fontUI, 'FontSize', 8.5, 'Orientation', 'horizontal');
set(ax3, 'FontName', fontUI, 'FontSize', 9);

% 4.4 Dong dien ly thuyet
ax4 = nexttile(tl4); hold(ax4, 'on'); grid(ax4, 'on'); ax4.GridAlpha = 0.25;
plot(ax4, t_meas, ia_sim,   'Color', [0.05 0.28 0.72], 'LineWidth', 1.6, 'DisplayName', 'i_a lý thuyết Cầu H [A] (dương khi kéo tải)');
plot(ax4, t_meas, iL_sim,   'Color', [0.00 0.50 0.55], 'LineWidth', 1.6, 'DisplayName', 'i_L lý thuyết cuộn cảm Boost [A]');
plot(ax4, t_meas, iout_sim, 'Color', [0.78 0.12 0.55], 'LineWidth', 1.6, 'DisplayName', 'i_{out} lý thuyết qua tải 80 \Omega [A]');
for gx = gLines, xline(ax4, gx, '--', 'Color', [0.45 0.45 0.45], 'HandleVisibility', 'off'); end
ylabel(ax4, 'Dòng điện [A]', 'FontName', fontUI, 'FontSize', 9.5, 'FontWeight', 'bold');
xlabel(ax4, 'Thời gian kịch bản 17 bậc Duty t [s]', 'FontName', fontUI, 'FontSize', 9.5, 'FontWeight', 'bold');
ylim(ax4, [0 7.2]); xlim(ax4, [0 tMax]);
legend(ax4, 'Location', 'northwest', 'FontName', fontUI, 'FontSize', 8.5, 'Orientation', 'horizontal');
set(ax4, 'FontName', fontUI, 'FontSize', 9);
linkaxes([ax1 ax2 ax3 ax4], 'x');

p4 = fullfile(outDir, 'Hinh4_MoPhong_LyThuyet_17Bac.png');
exportgraphics(fig4, p4, 'Resolution', 400, 'BackgroundColor', 'white');
close(fig4);
fprintf('Saved: %s\n', p4);

%% ====== HINH 5: SO SANH TRUC TIEP LY THUYET VS THUC NGHIEM (4 KENH CHINH) ===
fig5 = figure('Visible', 'off', 'Color', 'w', 'Units', 'pixels', 'Position', [20 20 1200 880]);
tl5 = tiledlayout(fig5, 4, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl5, 'SO SÁNH TRỰC TIẾP: Mô phỏng Lý thuyết (nét đứt) vs Dữ liệu Thực đo (nét liền gốc 100 Hz)', ...
    'FontName', fontUI, 'FontSize', 13, 'FontWeight', 'bold');
subtitle(tl5, 'Giúp nhận diện trực quan từng sai khác về biên độ, dấu, offset và kênh mất tín hiệu giữa mạch thực tế và lý thuyết', ...
    'FontName', fontUI, 'FontSize', 9, 'Color', [0.35 0.35 0.35]);

% 5.1 Toc do
ax1 = nexttile(tl5); hold(ax1, 'on'); grid(ax1, 'on'); ax1.GridAlpha = 0.25;
plot(ax1, t_meas, rpm_sim,        '--', 'Color', [0.49 0.18 0.56], 'LineWidth', 1.6, 'DisplayName', 'Lý thuyết: 4.300 – 8.500 rpm (tăng theo H, sụt theo B)');
plot(ax1, t_meas, TM.g_speed_rpm, '-',  'Color', [0.85 0.15 0.15], 'LineWidth', 1.2, 'DisplayName', 'Thực đo (PA0/PA1): 0 rpm — Khác biệt: mất xung Encoder');
for gx = gLines, xline(ax1, gx, ':', 'Color', [0.5 0.5 0.5], 'HandleVisibility', 'off'); end
ylabel(ax1, 'Tốc độ [rpm]', 'FontName', fontUI, 'FontSize', 9.5, 'FontWeight', 'bold');
ylim(ax1, [-600 9800]); xlim(ax1, [0 tMax]);
legend(ax1, 'Location', 'northwest', 'FontName', fontUI, 'FontSize', 8.3);
set(ax1, 'FontName', fontUI, 'FontSize', 9);

% 5.2 Dien ap Vrec & Vout
ax2 = nexttile(tl5); hold(ax2, 'on'); grid(ax2, 'on'); ax2.GridAlpha = 0.25;
plot(ax2, t_meas, vout_sim,          '--', 'Color', [0.82 0.12 0.18], 'LineWidth', 1.5, 'DisplayName', 'V_{out} Lý thuyết [V] (tăng áp tới ~46 V)');
plot(ax2, t_meas, vrec_sim,          '--', 'Color', [0.05 0.52 0.22], 'LineWidth', 1.5, 'DisplayName', 'V_{rec} Lý thuyết [V] (6 – 16 V)');
plot(ax2, t_meas, TM.g_boost_vrec_V, '-',  'Color', [0.05 0.52 0.22], 'LineWidth', 0.9, 'DisplayName', 'V_{rec} Thực đo PA5 [V] (0,7 – 2,65 V — thấp ~5,5x, cùng xu hướng!)');
plot(ax2, t_meas, TM.g_boost_vout_V, '-',  'Color', [0.82 0.12 0.18], 'LineWidth', 0.9, 'DisplayName', 'V_{out} Thực đo PA6 [V] (kẹt ~0,38 V)');
for gx = gLines, xline(ax2, gx, ':', 'Color', [0.5 0.5 0.5], 'HandleVisibility', 'off'); end
ylabel(ax2, 'Điện áp [V]', 'FontName', fontUI, 'FontSize', 9.5, 'FontWeight', 'bold');
ylim(ax2, [-2 52]); xlim(ax2, [0 tMax]);
legend(ax2, 'Location', 'northwest', 'FontName', fontUI, 'FontSize', 8.0, 'NumColumns', 2);
set(ax2, 'FontName', fontUI, 'FontSize', 9);

% 5.3 Dong cuon cam iL (Kenh khop hinh dang nhat!)
ax3 = nexttile(tl5); hold(ax3, 'on'); grid(ax3, 'on'); ax3.GridAlpha = 0.25;
plot(ax3, t_meas, iL_sim,                 '--', 'Color', [0.00 0.35 0.65], 'LineWidth', 1.6, 'DisplayName', 'i_L Lý thuyết [A]');
plot(ax3, t_meas, TM.g_boost_iL_A + 0.98, '-',  'Color', [0.00 0.55 0.45], 'LineWidth', 0.85, 'DisplayName', 'i_L Thực đo (PA3 + 0,98 A bù mốc 0 A) [A] — RẤT KHỚP hình dạng!');
plot(ax3, t_meas, TM.g_boost_iL_A,        ':',  'Color', [0.50 0.50 0.50], 'LineWidth', 0.80, 'DisplayName', 'i_L Thực đo gốc chưa bù (-0,98 A) [A]');
yline(ax3, 0, '-k', 'LineWidth', 0.5, 'HandleVisibility', 'off');
for gx = gLines, xline(ax3, gx, ':', 'Color', [0.5 0.5 0.5], 'HandleVisibility', 'off'); end
ylabel(ax3, 'Dòng i_L [A]', 'FontName', fontUI, 'FontSize', 9.5, 'FontWeight', 'bold');
ylim(ax3, [-1.4 5.5]); xlim(ax3, [0 tMax]);
legend(ax3, 'Location', 'northwest', 'FontName', fontUI, 'FontSize', 8.2);
set(ax3, 'FontName', fontUI, 'FontSize', 9);

% 5.4 Dong ia & iout
ax4 = nexttile(tl5); hold(ax4, 'on'); grid(ax4, 'on'); ax4.GridAlpha = 0.25;
plot(ax4, t_meas, ia_sim,            '--', 'Color', [0.05 0.28 0.72], 'LineWidth', 1.5, 'DisplayName', 'i_a Lý thuyết [A] (+0,9 → +4,9 A)');
plot(ax4, t_meas, iout_sim,          '--', 'Color', [0.78 0.12 0.55], 'LineWidth', 1.5, 'DisplayName', 'i_{out} Lý thuyết [A] (+0,15 → +0,58 A)');
plot(ax4, t_meas, TM.g_ia_A,         '-',  'Color', [0.05 0.28 0.72], 'LineWidth', 0.80, 'DisplayName', 'i_a Thực đo PA4 [A] (âm -8 → -11 A do sai mốc 0 A & ngược dấu)');
plot(ax4, t_meas, TM.g_boost_iout_A, '-',  'Color', [0.78 0.12 0.55], 'LineWidth', 0.85, 'DisplayName', 'i_{out} Thực đo PB0 [A] (kẹt offset ~5,8 A)');
yline(ax4, 0, '-k', 'LineWidth', 0.6, 'HandleVisibility', 'off');
for gx = gLines, xline(ax4, gx, ':', 'Color', [0.5 0.5 0.5], 'HandleVisibility', 'off'); end
ylabel(ax4, 'Dòng i_a, i_{out} [A]', 'FontName', fontUI, 'FontSize', 9.5, 'FontWeight', 'bold');
xlabel(ax4, 'Thời gian kịch bản 17 bậc Duty t [s]', 'FontName', fontUI, 'FontSize', 9.5, 'FontWeight', 'bold');
ylim(ax4, [-16.5 9.5]); xlim(ax4, [0 tMax]);
legend(ax4, 'Location', 'southwest', 'FontName', fontUI, 'FontSize', 7.8, 'NumColumns', 2);
set(ax4, 'FontName', fontUI, 'FontSize', 9);
linkaxes([ax1 ax2 ax3 ax4], 'x');

p5 = fullfile(outDir, 'Hinh5_SoSanh_LyThuyet_vs_ThucNghiem.png');
exportgraphics(fig5, p5, 'Resolution', 400, 'BackgroundColor', 'white');
close(fig5);
fprintf('Saved: %s\n', p5);

%% Ham dong hoc 1 buoc (1 ms) cho mo hinh DC775 + May phat + Boost co ton hao
function [w_next, ia, vrec, vout, iL, iout] = step_plant(w, Dh, Db, dt, ...
        Vbus, Kt1, Ke1, Ra1, R_hb, V_dt, Ke2, Kt2, Ra2, Vd_rect, J_eq, B_eq, Tf0, RL_bst, Rds_bst, Vd_bst, Rload)
    Vm1 = max(0.0, (1.0 - 2.0*Dh)*Vbus - V_dt);
    ia  = max(0.0, (Vm1 - Ke1*w) / (Ra1 + R_hb));
    Te1 = Kt1 * ia;

    % May phat + chinh luu + Boost khong ly tuong (trang thai gia tinh tren nhanh dien)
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
