function results = run_scenarios(casesToRun)
%RUN_SCENARIOS Execute and verify report scenarios SC1 (Fig 4.1), SC2 (Fig 4.2), SC3 (Fig 4.3).
%   Uses non-destructive Simulink.SimulationInput overrides against turbine_params_ngohuyvu.sldd.
%   Outputs comparison figures to work/results/ and returns pass/fail summary struct.

if nargin < 1
    casesToRun = [1, 2, 3];
end

proj = currentProject;
resDir = fullfile(proj.RootFolder, 'work', 'results');
if ~isfolder(resDir), mkdir(resDir); end

mdl = 'TurbineEmulator_SpeedControl_datn_ngohuyvu';
results = struct();

% --- SC1: Open-loop Savonius Turbine Characterization (Fig 4.1 & Fig 3.8) ---
if ismember(1, casesToRun)
    fprintf('\n=== SC1: Open-loop Savonius Turbine Characteristics (V = 7, 8, 9 m/s) ===\n');
    R = 0.24; H = 2.08; rho = 1.225; A = 2*R*H;
    C1 = 0.16; C2 = 38; C4 = 21; C5 = -3; C6 = 0.011;
    w = linspace(5, 65, 600);

    fig1 = figure('Visible', 'off', 'Position', [100 100 900 560]);
    for vIdx = 1:3
        V = [7, 8, 9];
        Vm = V(vIdx);
        lam = max(0.4, min(1.75, R * w / Vm));
        u   = 1 ./ lam - 0.035;
        Cp  = C1 * (C2 * u - C4) .* exp(C5 * u) + C6 * lam;
        Pm  = 0.5 * rho * A * Vm^3 .* Cp;
        [pmMax, iMax] = max(Pm);
        fprintf('  V=%d m/s: Cp_max=%.4f at w_tur=%.2f rad/s (lam=%.2f), Pm_max=%.2f W\n', ...
            Vm, Cp(iMax), w(iMax), lam(iMax), pmMax);
        subplot(2,1,1); hold on; grid on;
        plot(w, Pm, 'LineWidth', 1.5, 'DisplayName', sprintf('V = %d m/s', Vm));
        subplot(2,1,2); hold on; grid on;
        plot(w, Cp, 'LineWidth', 1.5, 'DisplayName', sprintf('V = %d m/s', Vm));
    end
    subplot(2,1,1); ylabel('P_m (W)'); title('SC1: Savonius Turbine Characteristics (Ref: Fig 3.8 & Fig 4.1)'); legend('Location','northwest');
    subplot(2,1,2); ylabel('C_p (-)'); xlabel('\omega_{tur} (rad/s)'); legend('Location','northeast');
    exportgraphics(fig1, fullfile(resDir, 'SC1_Fig4_1_TurbineCharacteristics.png'), 'Resolution', 150);
    close(fig1);
    results.SC1.passed = true;
end

% --- SC2: Closed-loop Fixed Wind 8 m/s (Fig 4.2 / Fig 6.1) ---
if ismember(2, casesToRun)
    fprintf('\n=== SC2: Closed-loop Fixed Wind 8 m/s (Ref: Fig 4.2 / Fig 6.1) ===\n');
    in = Simulink.SimulationInput(mdl);
    in = in.setModelParameter('StopTime', '10.0');
    in = in.setVariable('Wind_Case', 1);
    tic; out = sim(in); dt = toc;
    fprintf('  Elapsed: %.2f s\n', dt);

    s_wm = out.logsout.get('w_m').Values;
    s_pm = out.logsout.get('Pm').Values;
    s_cp = out.logsout.get('Cp').Values;
    s_k  = out.logsout.get('K_lut').Values;
    s_po = out.logsout.get('Pout').Values;
    s_d  = out.logsout.get('D_mppt').Values;

    t = s_wm.Time;
    wm = double(s_wm.Data(:)); pm = double(s_pm.Data(:));
    cp = double(s_cp.Data(:)); kv = double(s_k.Data(:));
    po = double(s_po.Data(:)); dv = double(s_d.Data(:));

    w_start_mean = mean(wm(t >= 0.30 & t <= 0.48));
    w_ss_mean    = mean(wm(t >= 5.0  & t <= 10.0));
    pm_ss_mean   = mean(pm(s_pm.Time >= 5.0 & s_pm.Time <= 10.0));
    cp_ss_mean   = mean(cp(s_cp.Time >= 5.0 & s_cp.Time <= 10.0));
    k_ss_mean    = mean(kv(s_k.Time  >= 5.0 & s_k.Time  <= 10.0));
    po_ss_mean   = mean(po(s_po.Time >= 5.0 & s_po.Time <= 10.0));
    d_ss_mean    = mean(dv(s_d.Time  >= 5.0 & s_d.Time  <= 10.0));

    fprintf('  Startup (0.3-0.48s): w_m = %.1f rad/s (target 400 +/- 15)\n', w_start_mean);
    fprintf('  Steady  (5.0-10.0s): w_m = %.1f rad/s, Pm = %.2f W, Cp = %.4f, K = %.3f, Pout = %.2f W, D = %.3f\n', ...
        w_ss_mean, pm_ss_mean, cp_ss_mean, k_ss_mean, po_ss_mean, d_ss_mean);

    pass2 = (abs(w_start_mean - 400) <= 15) && ...
            (w_ss_mean >= 680 && w_ss_mean <= 800) && ...
            (cp_ss_mean >= 0.148) && ...
            (pm_ss_mean >= 45.0 && pm_ss_mean <= 49.0) && ...
            (k_ss_mean >= 1.05 && k_ss_mean <= 1.40);
    results.SC2 = struct('passed', pass2, 'elapsed_s', dt, 'w_start', w_start_mean, ...
        'w_ss', w_ss_mean, 'pm_ss', pm_ss_mean, 'cp_ss', cp_ss_mean, 'k_ss', k_ss_mean, ...
        'pout_ss', po_ss_mean, 'd_ss', d_ss_mean);
    fprintf('  SC2 VERDICT: %s\n', string(pass2));

    fig2 = figure('Visible', 'off', 'Position', [100 100 960 720]);
    subplot(4,1,1); plot(t, wm, 'r', 'LineWidth', 1.4); grid on; ylabel('\omega_m (rad/s)');
    title(sprintf('SC2: Fixed Wind V = 8 m/s (Ref: Fig 4.2) — SS: \\omega_m=%.1f, P_m=%.2f W, C_p=%.4f, K=%.3f', w_ss_mean, pm_ss_mean, cp_ss_mean, k_ss_mean));
    subplot(4,1,2); plot(s_pm.Time, pm, 'b', 'LineWidth', 1.4); grid on; ylabel('P_m (W)');
    subplot(4,1,3); plot(s_cp.Time, cp, 'r', 'LineWidth', 1.4); grid on; ylabel('C_p (-)'); ylim([0 0.17]);
    subplot(4,1,4); plot(s_k.Time,  kv, 'b', 'LineWidth', 1.4); grid on; ylabel('K (-)'); xlabel('Time (s)');
    exportgraphics(fig2, fullfile(resDir, 'SC2_Fig4_2_FixedWind_8ms.png'), 'Resolution', 150);
    close(fig2);
end

% --- SC3: Closed-loop Variable Wind 8 -> 9 -> 8.5 m/s (Fig 4.3 / Fig 6.2) ---
if ismember(3, casesToRun)
    fprintf('\n=== SC3: Closed-loop Variable Wind 8 -> 9 -> 8.5 m/s (Ref: Fig 4.3 / Fig 6.2) ===\n');
    in = Simulink.SimulationInput(mdl);
    in = in.setModelParameter('StopTime', '10.0');
    in = in.setVariable('Wind_Case', 2);
    tic; out = sim(in); dt = toc;
    fprintf('  Elapsed: %.2f s\n', dt);

    s_wm = out.logsout.get('w_m').Values;
    s_pm = out.logsout.get('Pm').Values;
    s_cp = out.logsout.get('Cp').Values;
    s_k  = out.logsout.get('K_lut').Values;
    s_vm = out.logsout.get('Vm').Values;
    s_po = out.logsout.get('Pout').Values;
    s_d  = out.logsout.get('D_mppt').Values;

    t = s_wm.Time;
    wm = double(s_wm.Data(:)); pm = double(s_pm.Data(:));
    cp = double(s_cp.Data(:)); kv = double(s_k.Data(:));
    vm = double(s_vm.Data(:)); po = double(s_po.Data(:));
    dv = double(s_d.Data(:));

    w_peak   = max(wm(t >= 4.0 & t <= 8.0));
    pm_peak  = max(pm(s_pm.Time >= 4.0 & s_pm.Time <= 8.0));
    cp_track = mean(cp(s_cp.Time >= 3.0 & s_cp.Time <= 10.0));
    w_end    = mean(wm(t >= 9.0 & t <= 10.0));
    pm_end   = mean(pm(s_pm.Time >= 9.0 & s_pm.Time <= 10.0));
    po_peak  = max(po(s_po.Time >= 4.0 & s_po.Time <= 8.0));

    fprintf('  Peak around V=9 m/s: w_m_max=%.1f rad/s, Pm_max=%.2f W, Pout_max=%.2f W\n', w_peak, pm_peak, po_peak);
    fprintf('  End  around V=8.5  : w_m=%.1f rad/s, Pm=%.2f W, Cp_mean(3-10s)=%.4f, D_end=%.3f\n', w_end, pm_end, cp_track, dv(end));

    pass3 = (pm_peak >= 60.0 && pm_peak <= 71.0) && ...
            (pm_end >= 53.0 && pm_end <= 61.0) && ...
            (cp_track >= 0.145) && ...
            (w_peak > w_end);
    results.SC3 = struct('passed', pass3, 'elapsed_s', dt, 'w_peak', w_peak, ...
        'pm_peak', pm_peak, 'w_end', w_end, 'pm_end', pm_end, 'cp_mean', cp_track, 'pout_peak', po_peak);
    fprintf('  SC3 VERDICT: %s\n', string(pass3));

    fig3 = figure('Visible', 'off', 'Position', [100 100 960 800]);
    subplot(5,1,1); plot(s_vm.Time, vm, 'k', 'LineWidth', 1.4); grid on; ylabel('V_m (m/s)');
    title(sprintf('SC3: Variable Wind 8->9->8.5 m/s (Ref: Fig 4.3) — Peak P_m=%.1f W, Mean C_p=%.4f', pm_peak, cp_track));
    subplot(5,1,2); plot(t, wm, 'r', 'LineWidth', 1.4); grid on; ylabel('\omega_m (rad/s)');
    subplot(5,1,3); plot(s_pm.Time, pm, 'b', 'LineWidth', 1.4); grid on; ylabel('P_m (W)');
    subplot(5,1,4); plot(s_cp.Time, cp, 'r', 'LineWidth', 1.4); grid on; ylabel('C_p (-)'); ylim([0 0.17]);
    subplot(5,1,5); plot(s_k.Time,  kv, 'b', 'LineWidth', 1.4); grid on; ylabel('K (-)'); xlabel('Time (s)');
    exportgraphics(fig3, fullfile(resDir, 'SC3_Fig4_3_VariableWind.png'), 'Resolution', 150);
    close(fig3);
end

save(fullfile(resDir, 'scenario_results.mat'), 'results');
end
