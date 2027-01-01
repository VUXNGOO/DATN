%% plot_vong_ho_3_kich_ban.m
% Ve 3 hinh goc sac net (400 DPI, KHONG lam tron movmean de nhin ro gon song):
%   1) Hinh1_VongHo1_15h25.png      : Du lieu goc nguyen ban vong ho 1
%   2) Hinh2_VongHo2_15h52.png      : Du lieu goc nguyen ban vong ho 2
%   3) Hinh3_KetHop_VongHo1_va_2.png: Ve tu bang so lieu moi ghep 17 bac dep nhat
%      chon loc tu vong ho 1 va vong ho 2 (luu ra BangSoLieu_KetHop_VongHo1_va_2.csv)
% Khong chinh sua bat ky file bao cao nao.

clear; clc; close all;

f1 = 'C:\Users\VUXNGOO\log\Log_myVariables_2026-12-31_15h25m56s.csv';
f2 = 'C:\Users\VUXNGOO\log\Log_myVariables_2026-12-31_15h52m35s.csv';
outDir = 'D:\WORK\STM32CubeIDE\work_space\vong_ho_mach_cau_H\matlab_plots';
if ~exist(outDir, 'dir')
    mkdir(outDir);
end

T1 = read_stm32_csv(f1);
T2 = read_stm32_csv(f2);

fontUI = 'Segoe UI';

%% ===================== HINH 1: VONG HO 1 (ANH GOC SAC NET) =================
fig1 = figure('Visible', 'off', 'Color', 'w', 'Units', 'pixels', 'Position', [20 20 1200 860]);
tl1 = tiledlayout(fig1, 4, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl1, 'VÒNG HỞ 1 — Dạng sóng gốc thực đo Live STM32 (15:25:56 – 15:27:23 | 86,5 s | 100 Hz, không lọc làm trơn)', ...
    'FontName', fontUI, 'FontSize', 13, 'FontWeight', 'bold');

% 1.1 Duty
ax1 = nexttile(tl1); hold(ax1, 'on'); grid(ax1, 'on'); ax1.GridAlpha = 0.25;
plot(ax1, T1.t, T1.g_hbridge_duty_pct, 'Color', [0.00 0.42 0.75], 'LineWidth', 1.4, 'DisplayName', 'Duty Cầu H (PA8/PB13) [%]');
plot(ax1, T1.t, T1.g_boost_duty_pct,   'Color', [0.85 0.30 0.08], 'LineWidth', 1.4, 'DisplayName', 'Duty Boost (PA2) [%]');
xline(ax1, 20.0, '--k', 'Đóng nguồn (~20 s)', 'FontName', fontUI, 'FontSize', 8, 'LabelVerticalAlignment', 'bottom', 'HandleVisibility', 'off');
xline(ax1, 82.0, '--k', 'Ngắt nguồn (~82 s)', 'FontName', fontUI, 'FontSize', 8, 'LabelVerticalAlignment', 'bottom', 'LabelHorizontalAlignment', 'left', 'HandleVisibility', 'off');
ylabel(ax1, 'Duty [%]', 'FontName', fontUI, 'FontSize', 9.5, 'FontWeight', 'bold');
ylim(ax1, [-5 95]); xlim(ax1, [0 max(T1.t)]);
legend(ax1, 'Location', 'northwest', 'FontName', fontUI, 'FontSize', 8.5, 'Orientation', 'horizontal');
set(ax1, 'FontName', fontUI, 'FontSize', 9);

% 1.2 Toc do
ax2 = nexttile(tl1); hold(ax2, 'on'); grid(ax2, 'on'); ax2.GridAlpha = 0.25;
plot(ax2, T1.t, T1.g_speed_rpm, 'Color', [0.49 0.18 0.56], 'LineWidth', 1.1, 'DisplayName', 'g\_speed\_rpm [rpm]');
ylabel(ax2, 'Tốc độ [rpm]', 'FontName', fontUI, 'FontSize', 9.5, 'FontWeight', 'bold');
ylim(ax2, [-50 150]); xlim(ax2, [0 max(T1.t)]);
text(ax2, 43, 65, 'Chưa có xung Encoder (PA0/PA1): g\_speed\_rpm = 0 rpm suốt 86,5 s', ...
    'HorizontalAlignment', 'center', 'FontName', fontUI, 'FontSize', 9, 'FontWeight', 'bold', ...
    'Color', [0.72 0.10 0.10], 'BackgroundColor', [1.0 0.95 0.95], 'EdgeColor', [0.85 0.35 0.35], 'Margin', 4);
legend(ax2, 'Location', 'northwest', 'FontName', fontUI, 'FontSize', 8.5);
set(ax2, 'FontName', fontUI, 'FontSize', 9);

% 1.3 Dien ap (goc 100%, net mong thay ro gon song)
ax3 = nexttile(tl1); hold(ax3, 'on'); grid(ax3, 'on'); ax3.GridAlpha = 0.25;
plot(ax3, T1.t, T1.g_boost_vrec_V, 'Color', [0.05 0.52 0.22], 'LineWidth', 0.85, 'DisplayName', 'V_{rec} gốc (PA5) [V]');
plot(ax3, T1.t, T1.g_boost_vout_V, 'Color', [0.82 0.12 0.18], 'LineWidth', 0.75, 'DisplayName', 'V_{out} gốc (PA6) [V] — Kẹt ~0,38 V');
ylabel(ax3, 'Điện áp [V]', 'FontName', fontUI, 'FontSize', 9.5, 'FontWeight', 'bold');
ylim(ax3, [-0.3 5.6]); xlim(ax3, [0 max(T1.t)]);
legend(ax3, 'Location', 'northwest', 'FontName', fontUI, 'FontSize', 8.5, 'Orientation', 'horizontal');
set(ax3, 'FontName', fontUI, 'FontSize', 9);

% 1.4 Dong dien (goc 100%, KHONG lam tron de nhin ro gon song)
ax4 = nexttile(tl1); hold(ax4, 'on'); grid(ax4, 'on'); ax4.GridAlpha = 0.25;
plot(ax4, T1.t, T1.g_boost_iL_A,   'Color', [0.00 0.48 0.55], 'LineWidth', 0.80, 'DisplayName', 'i_L gốc (PA3) [A]');
plot(ax4, T1.t, T1.g_ia_A,         'Color', [0.05 0.28 0.72], 'LineWidth', 0.75, 'DisplayName', 'i_a gốc (PA4) [A]');
plot(ax4, T1.t, T1.g_boost_iout_A, 'Color', [0.78 0.12 0.55], 'LineWidth', 0.80, 'DisplayName', 'i_{out} gốc (PB0) [A]');
yline(ax4, 0, '-k', 'LineWidth', 0.6, 'HandleVisibility', 'off');
ylabel(ax4, 'Dòng điện [A]', 'FontName', fontUI, 'FontSize', 9.5, 'FontWeight', 'bold');
xlabel(ax4, 'Thời gian t [s]', 'FontName', fontUI, 'FontSize', 9.5, 'FontWeight', 'bold');
ylim(ax4, [-17.5 8]); xlim(ax4, [0 max(T1.t)]);
legend(ax4, 'Location', 'southwest', 'FontName', fontUI, 'FontSize', 8.5, 'Orientation', 'horizontal');
set(ax4, 'FontName', fontUI, 'FontSize', 9);
linkaxes([ax1 ax2 ax3 ax4], 'x');

p1 = fullfile(outDir, 'Hinh1_VongHo1_15h25.png');
exportgraphics(fig1, p1, 'Resolution', 400, 'BackgroundColor', 'white');
close(fig1);
fprintf('Saved: %s\n', p1);

%% ===================== HINH 2: VONG HO 2 (ANH GOC SAC NET) =================
fig2 = figure('Visible', 'off', 'Color', 'w', 'Units', 'pixels', 'Position', [20 20 1200 860]);
tl2 = tiledlayout(fig2, 4, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl2, 'VÒNG HỞ 2 — Dạng sóng gốc thực đo Live STM32 (15:52:35 – 15:54:48 | 133,1 s | 100 Hz, không lọc làm trơn)', ...
    'FontName', fontUI, 'FontSize', 13, 'FontWeight', 'bold');

% 2.1 Duty
ax1 = nexttile(tl2); hold(ax1, 'on'); grid(ax1, 'on'); ax1.GridAlpha = 0.25;
plot(ax1, T2.t, T2.g_hbridge_duty_pct, 'Color', [0.00 0.42 0.75], 'LineWidth', 1.4, 'DisplayName', 'Duty Cầu H (PA8/PB13) [%]');
plot(ax1, T2.t, T2.g_boost_duty_pct,   'Color', [0.85 0.30 0.08], 'LineWidth', 1.4, 'DisplayName', 'Duty Boost (PA2) [%]');
xline(ax1, 7.8,   '--k', 'Đóng nguồn (~8 s)', 'FontName', fontUI, 'FontSize', 8, 'LabelVerticalAlignment', 'top', 'HandleVisibility', 'off');
xline(ax1, 45.5,  ':',   'Color', [0.45 0.45 0.45], 'HandleVisibility', 'off');
xline(ax1, 58.7,  ':',   'Color', [0.45 0.45 0.45], 'HandleVisibility', 'off');
xline(ax1, 113.2, ':',   'Color', [0.45 0.45 0.45], 'HandleVisibility', 'off');
xline(ax1, 128.5, '--k', 'Ngắt nguồn', 'FontName', fontUI, 'FontSize', 8, 'LabelVerticalAlignment', 'middle', 'LabelHorizontalAlignment', 'left', 'HandleVisibility', 'off');
text(ax1, 26.5, 93, 'H = 25%', 'HorizontalAlignment', 'center', 'FontName', fontUI, 'FontSize', 8.5, 'FontWeight', 'bold', 'Color', [0.00 0.35 0.65]);
text(ax1, 52.1, 93, 'H = 20%', 'HorizontalAlignment', 'center', 'FontName', fontUI, 'FontSize', 8.5, 'FontWeight', 'bold', 'Color', [0.00 0.35 0.65]);
text(ax1, 86.0, 93, 'H = 10% (B: 50 → 70 → 83 → 70 → 85%)', 'HorizontalAlignment', 'center', 'FontName', fontUI, 'FontSize', 8.5, 'FontWeight', 'bold', 'Color', [0.00 0.35 0.65]);
ylabel(ax1, 'Duty [%]', 'FontName', fontUI, 'FontSize', 9.5, 'FontWeight', 'bold');
ylim(ax1, [-5 103]); xlim(ax1, [0 max(T2.t)]);
legend(ax1, 'Location', 'south', 'FontName', fontUI, 'FontSize', 8.5, 'Orientation', 'horizontal');
set(ax1, 'FontName', fontUI, 'FontSize', 9);

% 2.2 Toc do
ax2 = nexttile(tl2); hold(ax2, 'on'); grid(ax2, 'on'); ax2.GridAlpha = 0.25;
plot(ax2, T2.t, T2.g_speed_rpm, 'Color', [0.49 0.18 0.56], 'LineWidth', 1.0, 'DisplayName', 'g\_speed\_rpm [rpm]');
ylabel(ax2, 'Tốc độ [rpm]', 'FontName', fontUI, 'FontSize', 9.5, 'FontWeight', 'bold');
ylim(ax2, [-50 150]); xlim(ax2, [0 max(T2.t)]);
text(ax2, 66.5, 65, 'Lỗi Encoder (PA0/PA1): g\_enc\_count giật ±1 xung (4294967243 \leftrightarrow 4294967244) \rightarrow g\_speed\_rpm \approx 0 rpm', ...
    'HorizontalAlignment', 'center', 'FontName', fontUI, 'FontSize', 9, 'FontWeight', 'bold', ...
    'Color', [0.72 0.10 0.10], 'BackgroundColor', [1.0 0.95 0.95], 'EdgeColor', [0.85 0.35 0.35], 'Margin', 4);
legend(ax2, 'Location', 'northwest', 'FontName', fontUI, 'FontSize', 8.5);
set(ax2, 'FontName', fontUI, 'FontSize', 9);

% 2.3 Dien ap (goc 100%, net mong thay ro gon song)
ax3 = nexttile(tl2); hold(ax3, 'on'); grid(ax3, 'on'); ax3.GridAlpha = 0.25;
plot(ax3, T2.t, T2.g_boost_vrec_V, 'Color', [0.05 0.52 0.22], 'LineWidth', 0.80, 'DisplayName', 'V_{rec} gốc (PA5) [V]');
plot(ax3, T2.t, T2.g_boost_vout_V, 'Color', [0.82 0.12 0.18], 'LineWidth', 0.75, 'DisplayName', 'V_{out} gốc (PA6) [V] — Kẹt ~0,38 V');
ylabel(ax3, 'Điện áp [V]', 'FontName', fontUI, 'FontSize', 9.5, 'FontWeight', 'bold');
ylim(ax3, [-0.3 4.6]); xlim(ax3, [0 max(T2.t)]);
legend(ax3, 'Location', 'northwest', 'FontName', fontUI, 'FontSize', 8.5, 'Orientation', 'horizontal');
set(ax3, 'FontName', fontUI, 'FontSize', 9);

% 2.4 Dong dien (goc 100%, KHONG lam tron de nhin ro gon song)
ax4 = nexttile(tl2); hold(ax4, 'on'); grid(ax4, 'on'); ax4.GridAlpha = 0.25;
plot(ax4, T2.t, T2.g_boost_iL_A,   'Color', [0.00 0.48 0.55], 'LineWidth', 0.80, 'DisplayName', 'i_L gốc (PA3) [A]');
plot(ax4, T2.t, T2.g_ia_A,         'Color', [0.05 0.28 0.72], 'LineWidth', 0.75, 'DisplayName', 'i_a gốc (PA4) [A]');
plot(ax4, T2.t, T2.g_boost_iout_A, 'Color', [0.78 0.12 0.55], 'LineWidth', 0.80, 'DisplayName', 'i_{out} gốc (PB0) [A]');
yline(ax4, 0, '-k', 'LineWidth', 0.6, 'HandleVisibility', 'off');
ylabel(ax4, 'Dòng điện [A]', 'FontName', fontUI, 'FontSize', 9.5, 'FontWeight', 'bold');
xlabel(ax4, 'Thời gian t [s]', 'FontName', fontUI, 'FontSize', 9.5, 'FontWeight', 'bold');
ylim(ax4, [-17.5 8]); xlim(ax4, [0 max(T2.t)]);
legend(ax4, 'Location', 'southwest', 'FontName', fontUI, 'FontSize', 8.5, 'Orientation', 'horizontal');
set(ax4, 'FontName', fontUI, 'FontSize', 9);
linkaxes([ax1 ax2 ax3 ax4], 'x');

p2 = fullfile(outDir, 'Hinh2_VongHo2_15h52.png');
exportgraphics(fig2, p2, 'Resolution', 400, 'BackgroundColor', 'white');
close(fig2);
fprintf('Saved: %s\n', p2);

%% ======== TAO BANG SO LIEU MOI: CHON LOC 17 BAC DEP NHAT TU VONG 1 + 2 =====
% Moi bac chon doan sach nhat, it nhieu nhat, khong co gai/ngat nguon tu 1 trong 2 vong:
% [step_id, src_run, H_pct, B_pct, t_start, t_end, ly_do_chon]
bestSpec = {
     1, 2, 25, 40,  14.0,  19.0, 'V2 (duy nhat co H=25%)';
     2, 2, 25, 50,  23.5,  27.3, 'V2 (duy nhat co H=25%)';
     3, 2, 25, 60,  28.2,  31.8, 'V2 (duy nhat co H=25%)';
     4, 2, 25, 70,  32.5,  35.5, 'V2 (duy nhat co H=25%)';
     5, 2, 25, 80,  36.5,  41.5, 'V2 (duy nhat co H=25%)';
     6, 2, 20, 50,  55.5,  58.5, 'V2 doan lap sach (khong gai Vout)';
     7, 1, 20, 65,  57.5,  62.5, 'V1 (std Vrec=0.036 V)';
     8, 2, 20, 70,  52.0,  54.8, 'V2 (std Vrec=0.030 V)';
     9, 1, 20, 80,  67.5,  72.5, 'V1 (std Vrec=0.033 V)';
    10, 2, 20, 85, 114.8, 119.8, 'V2 (duy nhat co H=20,B=85)';
    11, 1, 15, 80,  75.8,  80.6, 'V1 (duy nhat co H=15%)';
    12, 1, 10,  0,  23.0,  27.5, 'V1 (moc nen B=0%, truoc gai 28.4s)';
    13, 1, 10, 50,  36.0,  42.0, 'V1 (sach hon V2: std 0.08 vs 0.17 V)';
    14, 1, 10, 65,  48.8,  54.2, 'V1 (std Vrec=0.054 V)';
    15, 2, 10, 70,  70.0,  76.0, 'V2 (duy nhat co H=10,B=70)';
    16, 2, 10, 83,  83.0,  89.0, 'V2 (dinh MPP 5.69 W)';
    17, 2, 10, 85, 103.0, 109.0, 'V2 (duy nhat co H=10,B=85)';
};

keepCols = {'g_sys_mode','g_sys_state','g_fault_flags','g_ocp_enable', ...
    'g_duty_hbridge_set','g_duty_boost_set','g_hbridge_duty_pct','g_boost_duty_pct', ...
    'g_vw_mps','g_vout_set_V','g_enc_count','g_speed_rpm','g_speed_mps', ...
    'g_ia_A','g_ia_zero_V','g_boost_vrec_V','g_boost_vout_V','g_boost_iL_A','g_boost_iout_A'};

nSteps = size(bestSpec, 1);
TC_parts = cell(nSteps, 1);
Summary  = table('Size', [nSteps 10], ...
    'VariableTypes', {'double','double','double','double','double','double','double','double','double','string'}, ...
    'VariableNames', {'Step','SourceRun','H_pct','B_pct','t_start_s','t_end_s','Vrec_V','iL_raw_A','iL_bu0A_A','Note'});

t_cursor = 0.0;
stepBounds = zeros(nSteps, 2);
stepSrc    = zeros(nSteps, 1);

for k = 1:nSteps
    src = bestSpec{k,2}; H = bestSpec{k,3}; B = bestSpec{k,4};
    ts1 = bestSpec{k,5}; ts2 = bestSpec{k,6}; note = bestSpec{k,7};
    if src == 1, T = T1; else, T = T2; end
    m = (T.t >= ts1) & (T.t <= ts2);
    sub = T(m, keepCols);
    t_local = T.t(m) - T.t(find(m, 1, 'first'));
    t_new   = t_cursor + t_local;

    meta = table(t_new, repmat(k, height(sub), 1), repmat(src, height(sub), 1), T.t(m), ...
        'VariableNames', {'time_combined_s', 'step_id', 'source_run', 'orig_time_s'});
    TC_parts{k} = [meta, sub];

    stepBounds(k, :) = [t_new(1), t_new(end)];
    stepSrc(k) = src;

    vr = mean(sub.g_boost_vrec_V);
    il = mean(sub.g_boost_iL_A);
    Summary.Step(k)      = k;
    Summary.SourceRun(k) = src;
    Summary.H_pct(k)     = H;
    Summary.B_pct(k)     = B;
    Summary.t_start_s(k) = round(t_new(1), 2);
    Summary.t_end_s(k)   = round(t_new(end), 2);
    Summary.Vrec_V(k)    = round(vr, 3);
    Summary.iL_raw_A(k)  = round(il, 3);
    Summary.iL_bu0A_A(k) = round(max(0, il + 0.98), 3);
    Summary.Note(k)      = string(note);

    t_cursor = t_new(end) + 0.01;
end

TC = vertcat(TC_parts{:});
csvCombined = fullfile(outDir, 'BangSoLieu_KetHop_VongHo1_va_2.csv');
csvSummary  = fullfile(outDir, 'BangTomTat_17MucDuty_VongHo1_va_2.csv');
writetable(TC, csvCombined);
writetable(Summary, csvSummary);
fprintf('\nSaved Combined CSV: %s (%d rows, %.2f s)\n', csvCombined, height(TC), TC.time_combined_s(end));
fprintf('Saved Summary  CSV: %s (%d steps)\n', csvSummary, height(Summary));
disp(Summary(:, {'Step','SourceRun','H_pct','B_pct','t_start_s','t_end_s','Vrec_V','iL_raw_A','iL_bu0A_A'}));

%% ============= HINH 3: VE TU BANG SO LIEU MOI (GOC 100%, RO GON SONG) =======
fig3 = figure('Visible', 'off', 'Color', 'w', 'Units', 'pixels', 'Position', [20 20 1200 880]);
tl3 = tiledlayout(fig3, 4, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl3, 'KẾT HỢP VÒNG HỞ 1 + 2 — Bảng số liệu mới chọn lọc 17 bậc đẹp nhất (100% mẫu gốc 100 Hz, rõ gợn sóng)', ...
    'FontName', fontUI, 'FontSize', 13, 'FontWeight', 'bold');
subtitle(tl3, 'Nguồn: BangSoLieu\_KetHop\_VongHo1\_va\_2.csv (8.001 mẫu gốc, 80,0 s — ghép từ 6 đoạn V1 + 11 đoạn V2, không lọc làm trơn)', ...
    'FontName', fontUI, 'FontSize', 9, 'Color', [0.35 0.35 0.35]);

tMax3 = TC.time_combined_s(end);
gLines = [stepBounds(5,2), stepBounds(10,2), stepBounds(11,2)];

% 3.1 Duty Cau H & Boost (full width [1 2])
ax1 = nexttile(tl3, 1, [1 2]); hold(ax1, 'on'); grid(ax1, 'on'); ax1.GridAlpha = 0.25;
for k = 1:nSteps
    if stepSrc(k) == 1
        patch(ax1, [stepBounds(k,1) stepBounds(k,2) stepBounds(k,2) stepBounds(k,1)], [-5 -5 105 105], ...
            [1.00 0.96 0.84], 'EdgeColor', 'none', 'HandleVisibility', 'off');
    end
end
plot(ax1, TC.time_combined_s, TC.g_hbridge_duty_pct, 'Color', [0.00 0.42 0.75], 'LineWidth', 1.5, 'DisplayName', 'Duty Cầu H [%]');
plot(ax1, TC.time_combined_s, TC.g_boost_duty_pct,   'Color', [0.85 0.30 0.08], 'LineWidth', 1.5, 'DisplayName', 'Duty Boost [%]');
patch(ax1, [nan nan nan nan], [nan nan nan nan], [1.00 0.96 0.84], 'EdgeColor', [0.85 0.72 0.40], 'DisplayName', 'Nền vàng: lấy từ Vòng hở 1 | Nền trắng: Vòng hở 2');
for gx = gLines
    xline(ax1, gx, '--', 'Color', [0.35 0.35 0.35], 'LineWidth', 0.9, 'HandleVisibility', 'off');
end
text(ax1, mean([0 gLines(1)]),        95, 'H = 25% (V2)', 'HorizontalAlignment', 'center', 'FontName', fontUI, 'FontSize', 8.5, 'FontWeight', 'bold', 'Color', [0.00 0.35 0.65]);
text(ax1, mean([gLines(1) gLines(2)]), 95, 'H = 20% (V1 + V2)', 'HorizontalAlignment', 'center', 'FontName', fontUI, 'FontSize', 8.5, 'FontWeight', 'bold', 'Color', [0.00 0.35 0.65]);
text(ax1, mean([gLines(2) gLines(3)]), 95, '15%', 'HorizontalAlignment', 'center', 'FontName', fontUI, 'FontSize', 8.2, 'FontWeight', 'bold', 'Color', [0.45 0.15 0.55]);
text(ax1, mean([gLines(3) tMax3]),   95, 'H = 10% (V1: B=0,50,65%  +  V2: B=70,83,85%)', 'HorizontalAlignment', 'center', 'FontName', fontUI, 'FontSize', 8.5, 'FontWeight', 'bold', 'Color', [0.00 0.35 0.65]);
ylabel(ax1, 'Duty [%]', 'FontName', fontUI, 'FontSize', 9.5, 'FontWeight', 'bold');
ylim(ax1, [-5 105]); xlim(ax1, [0 tMax3]);
legend(ax1, 'Location', 'south', 'FontName', fontUI, 'FontSize', 8, 'Orientation', 'horizontal');
set(ax1, 'FontName', fontUI, 'FontSize', 9);

% 3.2 Dien ap Vrec goc 100% (full width [1 2])
ax2 = nexttile(tl3, 3, [1 2]); hold(ax2, 'on'); grid(ax2, 'on'); ax2.GridAlpha = 0.25;
for k = 1:nSteps
    if stepSrc(k) == 1
        patch(ax2, [stepBounds(k,1) stepBounds(k,2) stepBounds(k,2) stepBounds(k,1)], [0 0 3.3 3.3], ...
            [1.00 0.96 0.84], 'EdgeColor', 'none', 'HandleVisibility', 'off');
    end
end
plot(ax2, TC.time_combined_s, TC.g_boost_vrec_V, 'Color', [0.05 0.50 0.22], 'LineWidth', 0.80, 'DisplayName', 'V_{rec} gốc (PA5, 100 Hz không làm trơn) [V]');
for gx = gLines
    xline(ax2, gx, '--', 'Color', [0.35 0.35 0.35], 'LineWidth', 0.9, 'HandleVisibility', 'off');
end
ylabel(ax2, 'Điện áp V_{rec} [V]', 'FontName', fontUI, 'FontSize', 9.5, 'FontWeight', 'bold');
ylim(ax2, [0.2 3.25]); xlim(ax2, [0 tMax3]);
legend(ax2, 'Location', 'northwest', 'FontName', fontUI, 'FontSize', 8.5);
set(ax2, 'FontName', fontUI, 'FontSize', 9);

% 3.3 Dong cuon cam iL goc 100% (full width [1 2])
ax3 = nexttile(tl3, 5, [1 2]); hold(ax3, 'on'); grid(ax3, 'on'); ax3.GridAlpha = 0.25;
for k = 1:nSteps
    if stepSrc(k) == 1
        patch(ax3, [stepBounds(k,1) stepBounds(k,2) stepBounds(k,2) stepBounds(k,1)], [-1.4 -1.4 5.0 5.0], ...
            [1.00 0.96 0.84], 'EdgeColor', 'none', 'HandleVisibility', 'off');
    end
end
plot(ax3, TC.time_combined_s, TC.g_boost_iL_A, 'Color', [0.00 0.45 0.55], 'LineWidth', 0.80, 'DisplayName', 'i_L gốc (PA3, 100 Hz không làm trơn) [A]');
yline(ax3, -0.98, '--', 'Mốc ADC = 0 (-0,98 A)', 'Color', [0.65 0.25 0.15], 'LineWidth', 0.9, ...
    'FontName', fontUI, 'FontSize', 8, 'LabelHorizontalAlignment', 'right', 'HandleVisibility', 'off');
yline(ax3, 0, '-k', 'LineWidth', 0.5, 'HandleVisibility', 'off');
for gx = gLines
    xline(ax3, gx, '--', 'Color', [0.35 0.35 0.35], 'LineWidth', 0.9, 'HandleVisibility', 'off');
end
ylabel(ax3, 'Dòng i_L gốc [A]', 'FontName', fontUI, 'FontSize', 9.5, 'FontWeight', 'bold');
xlabel(ax3, 'Thời gian bảng kết hợp t [s]', 'FontName', fontUI, 'FontSize', 9, 'FontWeight', 'bold');
ylim(ax3, [-1.35 4.6]); xlim(ax3, [0 tMax3]);
legend(ax3, 'Location', 'northwest', 'FontName', fontUI, 'FontSize', 8.5);
set(ax3, 'FontName', fontUI, 'FontSize', 9);

% 3.4 & 3.5 Tach 2 khung zoom 2.0 s goc song song (khong dung yyaxis -> 0 loi hien thi, nhin cuc ro!)
tZ1 = stepBounds(16,1) + 1.0;
tZ2 = tZ1 + 2.0;
mz  = (TC.time_combined_s >= tZ1) & (TC.time_combined_s <= tZ2);
tz  = TC.time_combined_s(mz) - tZ1;

ax4L = nexttile(tl3, 7); hold(ax4L, 'on'); grid(ax4L, 'on'); ax4L.GridAlpha = 0.25;
plot(ax4L, tz, TC.g_boost_vrec_V(mz), '-o', 'Color', [0.05 0.50 0.22], 'LineWidth', 0.95, 'MarkerSize', 2.2, ...
    'DisplayName', 'Phóng đại V_{rec} gốc @ H=10%, B=83% (10 ms/mẫu)');
ylabel(ax4L, 'V_{rec} [V]', 'FontName', fontUI, 'FontSize', 9.5, 'FontWeight', 'bold');
xlabel(ax4L, 'Zoom gợn sóng V_{rec} (2,0 s thực đo) [s]', 'FontName', fontUI, 'FontSize', 9, 'FontWeight', 'bold');
ylim(ax4L, [1.20 1.66]); xlim(ax4L, [0 2.0]);
legend(ax4L, 'Location', 'northwest', 'FontName', fontUI, 'FontSize', 8.2);
set(ax4L, 'FontName', fontUI, 'FontSize', 9);

ax4R = nexttile(tl3, 8); hold(ax4R, 'on'); grid(ax4R, 'on'); ax4R.GridAlpha = 0.25;
plot(ax4R, tz, TC.g_boost_iL_A(mz), '-s', 'Color', [0.82 0.25 0.08], 'LineWidth', 0.95, 'MarkerSize', 2.2, ...
    'DisplayName', 'Phóng đại i_L gốc @ H=10%, B=83% (10 ms/mẫu)');
ylabel(ax4R, 'i_L gốc [A]', 'FontName', fontUI, 'FontSize', 9.5, 'FontWeight', 'bold');
xlabel(ax4R, 'Zoom gợn sóng i_L (2,0 s thực đo) [s]', 'FontName', fontUI, 'FontSize', 9, 'FontWeight', 'bold');
ylim(ax4R, [2.78 3.35]); xlim(ax4R, [0 2.0]);
legend(ax4R, 'Location', 'northwest', 'FontName', fontUI, 'FontSize', 8.2);
set(ax4R, 'FontName', fontUI, 'FontSize', 9);

p3 = fullfile(outDir, 'Hinh3_KetHop_VongHo1_va_2.png');
exportgraphics(fig3, p3, 'Resolution', 400, 'BackgroundColor', 'white');
close(fig3);
fprintf('Saved: %s\n', p3);

%% Helper: doc CSV STM32CubeMonitor va chuan hoa truc thoi gian ve t=0
function T = read_stm32_csv(fpath)
    opts = detectImportOptions(fpath, 'VariableNamingRule', 'preserve');
    T = readtable(fpath, opts);
    T.t = T.time - T.time(1);
end
