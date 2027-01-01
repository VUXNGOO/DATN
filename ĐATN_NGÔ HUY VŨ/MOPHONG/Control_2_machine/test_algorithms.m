function tests = test_algorithms
%TEST_ALGORITHMS Standalone R2023a unit tests for CpFunction, 2-D LUT, and PSF-P&O MPPT.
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
rootDir = fileparts(mfilename('fullpath'));
ddPath = fullfile(rootDir, 'turbine_params_ngohuyvu.sldd');
try
    dd = Simulink.data.dictionary.open(ddPath);
catch
    create_params_dd(ddPath);
    dd = Simulink.data.dictionary.open(ddPath);
end
cleanupDD = onCleanup(@() close(dd));
sec = getSection(dd, 'Design Data');
w_bp  = getValue(getEntry(sec, 'Lut_Wbp'));
te_bp = getValue(getEntry(sec, 'Lut_Tebp'));
Ktab  = getValue(getEntry(sec, 'Lut_Ktable'));

F = griddedInterpolant({w_bp, te_bp}, Ktab, 'linear', 'nearest');
verifyEqual(testCase, F(700, abs(-0.06)), 1.1970, 'AbsTol', 1e-4);
verifyEqual(testCase, F(2500, 0.50), 1.1094, 'AbsTol', 1e-4);
verifyEqual(testCase, F(50, 0.001), 1.1899, 'AbsTol', 1e-4);
end

function testCompensatedPsfPoMpptConvergesAndHolds(testCase)
rootDir = fileparts(mfilename('fullpath'));
srcName = 'TurbineEmulator_SpeedControl_datn_ngohuyvu_Compensated_R2023a';
wasLoaded = bdIsLoaded(srcName);
if ~wasLoaded
    load_system(fullfile(rootDir, [srcName '.slx']));
    cleanupSrc = onCleanup(@() close_system(srcName, 0)); %#ok<NASGU>
end

rt = sfroot;
srcChart = rt.find('-isa', 'Stateflow.EMChart', 'Path', ...
    [srcName '/Bộ điều khiển MPPT P&O1/MATLAB Function3']);
assert(~isempty(srcChart), 'MATLAB Function3 not found in R2023a compensated model.');

mdl = 'tmp_test_psf_mppt_2023a';
if bdIsLoaded(mdl), close_system(mdl, 0); end
new_system(mdl);
cleanupTmp = onCleanup(@() close_system(mdl, 0)); %#ok<NASGU>

add_block('simulink/User-Defined Functions/MATLAB Function', [mdl '/MPPT']);
add_block('simulink/User-Defined Functions/MATLAB Function', [mdl '/Plant']);
add_block('simulink/Discrete/Unit Delay', [mdl '/Z1'], 'InitialCondition', '0.5', 'SampleTime', '1e-4');
add_block('simulink/Sources/Digital Clock', [mdl '/Clk'], 'SampleTime', '1e-4');
add_block('simulink/Sinks/Out1', [mdl '/D_out']);

chM = rt.find('-isa', 'Stateflow.EMChart', 'Path', [mdl '/MPPT']);
chM.Script = srcChart.Script;
chP = rt.find('-isa', 'Stateflow.EMChart', 'Path', [mdl '/Plant']);
% Approximate 8 m/s shaft speed & P_comp response vs D (MPP at D=0.58, w_m=768.5, P=48.2)
chP.Script = sprintf([ ...
    'function [U, P, wm] = fcn(D, t)\n' ...
    'if t < 0.2\n' ...
    '    U = 0.0; P = 0.0; wm = 400.0;\n' ...
    'else\n' ...
    '    wm = max(400.0, 768.5 - 950.0 * (D - 0.58));\n' ...
    '    P  = max(0.0, 48.24 * (1.0 - ((D - 0.58) / 0.25)^2));\n' ...
    '    U  = sqrt(6.0 * 0.5 * P);\n' ...
    'end\n' ...
    'end\n']);

add_line(mdl, 'Z1/1',    'Plant/1');
add_line(mdl, 'Clk/1',   'Plant/2');
add_line(mdl, 'Plant/1', 'MPPT/1');
add_line(mdl, 'Plant/2', 'MPPT/2');
add_line(mdl, 'Clk/1',   'MPPT/3');
add_line(mdl, 'Plant/3', 'MPPT/4');
add_line(mdl, 'MPPT/1',  'Z1/1');
add_line(mdl, 'MPPT/1',  'D_out/1');

set_param(mdl, 'SolverType', 'Fixed-step', 'FixedStep', '1e-4', 'StopTime', '4.0');
out = sim(Simulink.SimulationInput(mdl));

t = out.yout{1}.Values.Time;
D = double(out.yout{1}.Values.Data(:));

verifyTrue(testCase, all(isfinite(D)), 'D must stay finite');
verifyEqual(testCase, mean(D(t < 0.99)), 0.50, 'AbsTol', 1e-6);
idxSS = t >= 2.5;
verifyEqual(testCase, mean(D(idxSS)), 0.58, 'AbsTol', 0.025);
verifyLessThanOrEqual(testCase, max(D(idxSS)) - min(D(idxSS)), 0.025);
end
