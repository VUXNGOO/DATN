function tests = test_algorithms
%TEST_ALGORITHMS Unit tests for CpFunction, clamped 2-D LUT, and Hill-Climbing P&O MPPT.
tests = functiontests(localfunctions);
end

function testCpCurveMatchesReportTable32(testCase)
R = 0.24; H = 2.08; rho = 1.225; A = 2*R*H;
C1 = 0.16; C2 = 38; C4 = 21; C5 = -3; C6 = 0.011;
lam = 0.4:0.005:1.75;
u = 1./lam - 0.035;
Cp = C1*(C2*u - C4).*exp(C5*u) + C6*lam;
[cpMax, idx] = max(Cp);
verifyEqual(testCase, cpMax, 0.1541, 'AbsTol', 5e-4);
verifyEqual(testCase, lam(idx), 1.10, 'AbsTol', 0.02);
Pm8 = 0.5 * rho * A * 8^3 * cpMax;
verifyEqual(testCase, Pm8, 48.24, 'AbsTol', 0.2);
end

function testLut2DClampingMatchesTable36(testCase)
dd = Simulink.data.dictionary.open('turbine_params_ngohuyvu.sldd');
sec = getSection(dd, 'Design Data');
w_bp  = getValue(getEntry(sec, 'Lut_Wbp'));
te_bp = getValue(getEntry(sec, 'Lut_Tebp'));
Ktab  = getValue(getEntry(sec, 'Lut_Ktable'));

% Clamped bilinear lookup (mirrors Torque_loss_compensation_wrapper.c & blk_979 Clip)
F = griddedInterpolant({w_bp, te_bp}, Ktab, 'linear', 'nearest');

% In-range exact corner & negative Te magnitude
verifyEqual(testCase, F(700, abs(-0.06)), 1.1970, 'AbsTol', 1e-4);
% OOB high (previously triggered out-of-bounds array read in C wrapper)
verifyEqual(testCase, F(2500, 0.50), 1.1094, 'AbsTol', 1e-4);
% OOB low
verifyEqual(testCase, F(50, 0.001), 1.1899, 'AbsTol', 1e-4);
end

function testHillClimbingMPPTClimbingAndZeroPowerGuard(testCase)
% Exercise exact MATLAB Function3 Hill-Climbing P&O logic inside a fast standalone harness
mdl = 'tmp_test_mppt_algo';
if bdIsLoaded(mdl), close_system(mdl, 0); end
new_system(mdl);
cleanupObj = onCleanup(@() close_system(mdl, 0));

srcChart = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', ...
    Simulink.ID.getFullName('TurbineEmulator_SpeedControl_datn_ngohuyvu:910'));
assert(~isempty(srcChart), 'Open TurbineEmulator_SpeedControl_datn_ngohuyvu first.');

add_block('simulink/User-Defined Functions/MATLAB Function', [mdl '/MPPT']);
add_block('simulink/User-Defined Functions/MATLAB Function', [mdl '/Plant']);
add_block('simulink/Discrete/Unit Delay', [mdl '/Z1'], 'InitialCondition', '0.5', 'SampleTime', '1e-4');
add_block('simulink/Sources/Digital Clock', [mdl '/Clk'], 'SampleTime', '1e-4');
add_block('simulink/Sinks/Out1', [mdl '/D_out']);
add_block('simulink/Sinks/Out1', [mdl '/P_out']);

rt = sfroot;
chM = rt.find('-isa', 'Stateflow.EMChart', 'Path', [mdl '/MPPT']);
chM.Script = srcChart.Script;
chP = rt.find('-isa', 'Stateflow.EMChart', 'Path', [mdl '/Plant']);
chP.Script = sprintf([ ...
    'function [U, P] = fcn(D, t)\n' ...
    'if t < 0.2\n' ...
    '    P = 0.0; U = 0.0;\n' ...
    'else\n' ...
    '    P = max(0.0, 50.0 * (1.0 - ((D - 0.65) / 0.4)^2));\n' ...
    '    U = sqrt(6.0 * P);\n' ...
    'end\n' ...
    'end\n']);

add_line(mdl, 'Z1/1',    'Plant/1');
add_line(mdl, 'Clk/1',   'Plant/2');
add_line(mdl, 'Plant/1', 'MPPT/1');
add_line(mdl, 'Plant/2', 'MPPT/2');
add_line(mdl, 'Clk/1',   'MPPT/3');
add_line(mdl, 'MPPT/1',  'Z1/1');
add_line(mdl, 'MPPT/1',  'D_out/1');
add_line(mdl, 'Plant/2', 'P_out/1');

set_param(mdl, 'SolverType', 'Fixed-step', 'FixedStep', '1e-4', 'StopTime', '5.0');
out = sim(Simulink.SimulationInput(mdl));

t = out.yout{1}.Values.Time;
D = double(out.yout{1}.Values.Data(:));
P = double(out.yout{2}.Values.Data(:));

verifyTrue(testCase, all(isfinite(D)), 'D must stay finite after P=0');
verifyEqual(testCase, mean(D(t < 0.99)), 0.5, 'AbsTol', 1e-6);
idxSS = t >= 3.5;
verifyGreaterThanOrEqual(testCase, mean(D(idxSS)), 0.62);
verifyLessThanOrEqual(testCase,    mean(D(idxSS)), 0.68);
verifyGreaterThanOrEqual(testCase, mean(P(idxSS)), 49.5);
end
