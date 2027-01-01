function create_params_dd(ddPath)
%CREATE_PARAMS_DD Build or recreate data/turbine_params_ngohuyvu.sldd from report specs.
%   Sources:
%     - DATNKS_20252_PhamThaiDuong.docx (Tables 3.1-3.7, 5.1; Figs 3.16-4.3)
%     - NguyenDinhKhanh_241787E_DATNKS_EE5201.docx (Ch. 3, 6)

if nargin < 1
    proj = currentProject;
    ddPath = fullfile(proj.RootFolder, 'data', 'turbine_params_ngohuyvu.sldd');
end

Simulink.data.dictionary.closeAll('-discard');
if isfile(ddPath)
    delete(ddPath);
end

dd = Simulink.data.dictionary.create(ddPath);
sec = getSection(dd, 'Design Data');

% --- 1. Savonius Turbine (Table 3.1 & 3.2) ---
addEntry(sec, 'Tur_R',       0.24);          % Blade radius [m]
addEntry(sec, 'Tur_H',       2.08);          % Blade height [m] (A = 2*R*H = 0.9984 m^2)
addEntry(sec, 'Tur_Rho',     1.225);         % Air density [kg/m^3]
addEntry(sec, 'Tur_Cp_C1',   0.16);
addEntry(sec, 'Tur_Cp_C2',   38.0);
addEntry(sec, 'Tur_Cp_C4',   21.0);
addEntry(sec, 'Tur_Cp_C5',  -3.0);
addEntry(sec, 'Tur_Cp_C6',   0.011);
addEntry(sec, 'Tur_LamMin',  0.4);           % Lower TSR clamp [-]
addEntry(sec, 'Tur_LamMax',  1.75);          % Upper TSR clamp [-]
addEntry(sec, 'Tur_Wmin',    0.1);           % Min turbine speed guard [rad/s]
addEntry(sec, 'Tur_Wmax',    100.0);         % Max turbine speed [rad/s]
addEntry(sec, 'Tur_J',       0.01);          % Virtual turbine inertia [kg*m^2]
addEntry(sec, 'Tur_Gear',    12000/575);     % Virtual gearbox ratio (~20.87, report p.29)
addEntry(sec, 'Tur_Beta',    0.0);           % Fixed pitch angle [deg]

% --- 2. Wind Scenarios (Figs 4.1, 4.2, 4.3) ---
% Wind_Case: 1 = fixed 8 m/s (Fig 4.2), 2 = variable 8->9->8.5 m/s (Fig 4.3), 3 = fixed 7 m/s (Fig 4.1)
addEntry(sec, 'Wind_Case',   1);
addEntry(sec, 'Wind_V_nom',  8.0);
addEntry(sec, 'Wind_V_low',  7.0);
addEntry(sec, 'Wind_T_bp',   [0, 2.0, 6.0, 10.0]);
addEntry(sec, 'Wind_V_bp',   [8.0, 8.0, 9.0, 8.5]);

% --- 3. DC 775 Motors (Tables 3.4 & 5.1) ---
J_mot = 7.1e-5;                              % Single DC 775 inertia [kg*m^2] (Table 3.4)
addEntry(sec, 'Mot_Ra',      0.5);           % Armature resistance [Ohm]
addEntry(sec, 'Mot_La',      0.02);          % Armature inductance [H]
addEntry(sec, 'Mot_Kt',      0.010189);      % Torque constant [N*m/A]
addEntry(sec, 'Mot_Ke',      0.010189);      % Back-EMF constant [V*s/rad] (fixed from 0.0191)
addEntry(sec, 'Mot_J1',      J_mot);         % Motor I inertia [kg*m^2]
addEntry(sec, 'Mot_J2',      J_mot);         % Motor II inertia [kg*m^2]
addEntry(sec, 'Mot_Bm',      0.0);           % Viscous friction (loss injected via Lut_Ktable)
addEntry(sec, 'Mot_Tf',      0.0);           % Coulomb friction
addEntry(sec, 'Mot_Vdc',     24.0);          % H-bridge DC bus [V]
addEntry(sec, 'Mot_Fsw',     10000);         % H-bridge PWM frequency [Hz]

% --- 4. Cascaded PI Controllers (Eqs 3.19-3.20, 3.27-3.28 & Table 3.7) ---
% Current loop: w_cc = 2*pi*500 rad/s (pole-zero cancellation Ra/La)
% Speed loop:   w_cs = w_cc/5 = 2*pi*100 rad/s, w_pi = w_cs/5, J = 7.1e-5
w_cc = 2 * pi * 500;
w_cs = w_cc / 5;
Kpc  = 0.02 * w_cc;                          % 62.8319 (Table 3.7 = 62.8)
Kic  = 0.5  * w_cc;                          % 1570.8  (Eq 3.20; Table 3.7 had typo 3170)
Kps  = J_mot * w_cs / 0.010189;              % 4.378   (Table 3.7 = 4.38)
Kis  = Kps * (w_cs / 5);                     % 550.2   (Table 3.7 = 548.6 / text 549.6)

addEntry(sec, 'Ctrl_Kpc',       Kpc);
addEntry(sec, 'Ctrl_Kic',       Kic);
addEntry(sec, 'Ctrl_Kps',       Kps);
addEntry(sec, 'Ctrl_Kis',       Kis);
addEntry(sec, 'Ctrl_IaMax',     15.0);       % Current clamp [A]
addEntry(sec, 'Ctrl_VaMax',     24.0);       % Voltage clamp [V]
addEntry(sec, 'Ctrl_WrefStart', 400.0);      % Startup speed [rad/s] (Figs 4.2, 4.3)
addEntry(sec, 'Ctrl_WrefMax',   1200.0);     % Upper speed limit [rad/s] (<1256 rated)
addEntry(sec, 'Ctrl_TswStart',  0.5);        % Startup -> turbine emulation switch [s]
addEntry(sec, 'Ctrl_TswMppt',   1.0);        % Fixed D=0.5 -> MPPT switch [s]

% --- 5. Boost Converter & MPPT P&O ---
addEntry(sec, 'Bst_L',       2e-4);          % Boost inductance [H]
addEntry(sec, 'Bst_C',       2200e-6);       % Output capacitor [F]
addEntry(sec, 'Bst_R1',      6.0);           % Nominal resistive load [Ohm]
addEntry(sec, 'Bst_R2',      15.0);          % Alternate resistive load [Ohm]
addEntry(sec, 'Bst_Fsw',     5000);          % Boost PWM freq [Hz] (40 pts/T @ 5us -> 2.5% res == Mppt_Step)
addEntry(sec, 'Bst_Ts',      5e-6);          % Powergui & Fixed-step sample time [s]
addEntry(sec, 'Mean_Freq',   1000);          % Averaging window freq [Hz] (1 ms)

addEntry(sec, 'Mppt_Dinit',  0.5);           % Fixed duty before t=1.0 s [-]
addEntry(sec, 'Mppt_Dstart', 0.5);           % Bumpless hold value before t=1.0 s [-]
addEntry(sec, 'Mppt_Step',   0.025);         % P&O step size [-]
addEntry(sec, 'Mppt_Ts',     1e-4);          % MPPT sampling time [s]
addEntry(sec, 'Mppt_Tupd',   0.25);          % P&O update period [s] (>= mech settling)
addEntry(sec, 'Mppt_Tstart', 1.0);           % P&O enable time [s]
addEntry(sec, 'Mppt_Dmin',   0.10);          % Lower duty limit [-]
addEntry(sec, 'Mppt_Dmax',   0.85);          % Upper duty limit [-]
addEntry(sec, 'Mppt_dPth',   1.0);           % Deadband threshold [%]

% --- 6. Torque Loss Compensation 2-D LUT (Table 3.6) ---
addEntry(sec, 'Lut_Wbp',  [200 300 400 500 600 700 800 900 1000 1100 1200 1300]);
addEntry(sec, 'Lut_Tebp', [0.02 0.04 0.06 0.08 0.10 0.12 0.14 0.16]);
addEntry(sec, 'Lut_Ktable', [ ...
    1.1899 1.0874 1.0549 1.0416 1.0336 1.0287 1.0237 1.0187; ...
    1.2662 1.1168 1.0766 1.0583 1.0460 1.0390 1.0326 1.0262; ...
    1.3650 1.1491 1.0991 1.0754 1.0606 1.0505 1.0414 1.0323; ...
    1.4880 1.1884 1.1278 1.0945 1.0739 1.0617 1.0503 1.0389; ...
    1.6267 1.2407 1.1578 1.1171 1.0899 1.0751 1.0592 1.0433; ...
    1.7946 1.3090 1.1970 1.1396 1.1077 1.0906 1.0700 1.0494; ...
    1.9056 1.3486 1.2227 1.1593 1.1259 1.1042 1.0818 1.0594; ...
    2.0166 1.3882 1.2484 1.1790 1.1441 1.1178 1.0936 1.0694; ...
    2.1276 1.4278 1.2741 1.1987 1.1623 1.1314 1.1054 1.0794; ...
    2.2386 1.4674 1.2998 1.2184 1.1805 1.1450 1.1172 1.0894; ...
    2.3496 1.5070 1.3255 1.2381 1.1987 1.1586 1.1290 1.0994; ...
    2.4606 1.5466 1.3512 1.2578 1.2169 1.1722 1.1408 1.1094]);

% --- 7. Torque & Power Compensation Parameters (Compensated Model) ---
addEntry(sec, 'Bst_Vf',         0.8);        % Boost diode forward drop [V]
addEntry(sec, 'Ctrl_WrefRate',  1200.0);     % Soft-start speed slew limit [rad/s^2]
addEntry(sec, 'Ctrl_TffGain',   1.0);        % Generator load-torque feedforward gain [-]
addEntry(sec, 'Bst_Fsw_Comp',   4000);       % Boost PWM freq [Hz] (50 pts/T @ 5us -> 2.0% res)
addEntry(sec, 'Mppt_Step_Comp', 0.02);       % P&O step aligned with 2.0% PWM resolution [-]
addEntry(sec, 'Comp_TauF',      0.005);      % Torque feedback LPF time constant [s]

saveChanges(dd);
close(dd);
fprintf('Created Data Dictionary: %s\n', ddPath);
end
