function results = runTurbineEmulator(mode, options)
%runTurbineEmulator Bo cong cu hop nhat chay mo phong he gia lap Turbine gio Savonius.
%   Gop toan bo tao tu dien thong so (.sldd), mo mo hinh (.slx), chay kich ban
%   SC1-SC3, ve do thi va kiem thu thuat toan vao duy nhat 1 file .m (R2023a+).
%
%   Cach dung nhanh:
%       runTurbineEmulator()           % Mac dinh "open": kiem tra .sldd & mo Simulink
%       runTurbineEmulator("setup")    % Chi tao / dong bo lai file thong so .sldd
%       runTurbineEmulator("test")     % Chay 3 bai kiem thu nhanh (Cp, LUT K, MPPT)
%       runTurbineEmulator("sc1")      % Ve dac tinh tinh Savonius (V = 7, 8, 8.5, 9 m/s)
%       runTurbineEmulator("sc2")      % Chay vong kin gio co dinh 8 m/s (10 s)
%       runTurbineEmulator("sc3")      % Chay vong kin gio bien thien 7->9->12->9->8 m/s (8.3 s)
%       runTurbineEmulator("all")      % Chay tron bo: setup -> test -> sc1 -> sc2 -> sc3
%
%   Tuy chon Name=Value:
%       ModelName - Ten file .slx (bo trong de tu nhan dien ban co bu trong thu muc)
%       StopTime  - Thoi gian mo phong [s] (mac dinh 10.0)
%       RebuildDD - true de tao lai file .sldd bat ke da ton tai (mac dinh false)
%       SavePlots - true de xuat do thi PNG vao thu muc results/ (mac dinh true)
%       ShowPlots - true de hien thi cua so do thi tren man hinh (mac dinh true)

    arguments
        mode (1,1) string {mustBeMember(mode, ...
            ["open", "setup", "test", "sc1", "sc2", "sc3", "all"])} = "open"
        options.ModelName (1,1) string = ""
        options.StopTime (1,1) double {mustBePositive, mustBeFinite} = 8.3
        options.RebuildDD (1,1) logical = false
        options.SavePlots (1,1) logical = true
        options.ShowPlots (1,1) logical = true
    end

    %% 1. Dinh vi thu muc & dam bao duong dan MATLAB
    paths = resolvePaths(options.ModelName);
    addedPaths = ensureSearchPaths(paths);
    cleanupPath = onCleanup(@() restoreSearchPaths(addedPaths));

    %% 2. Khoi tao / kiem tra tu dien thong so (.sldd)
    ensureDictionary(paths.ddFile, options.RebuildDD);

    %% 3. Dieu phoi che do chay theo tham so mode
    results = struct( ...
        Mode=mode, ...
        ModelFile=paths.modelFile, ...
        DictionaryFile=paths.ddFile, ...
        Tests=[], ...
        SC1=[], ...
        SC2=[], ...
        SC3=[]);

    switch mode
        case "setup"
            fprintf("Da san sang tu dien thong so: %s\n", paths.ddFile);

        case "open"
            openSimulinkModel(paths.modelFile, paths.modelName);

        case "test"
            results.Tests = runSelfTests(paths);

        case "sc1"
            results.SC1 = runSC1(paths, options);

        case "sc2"
            results.SC2 = runDynamicCase(paths, 1, "SC2", options);

        case "sc3"
            results.SC3 = runDynamicCase(paths, 2, "SC3", options);

        case "all"
            results.Tests = runSelfTests(paths);
            results.SC1 = runSC1(paths, options);
            results.SC2 = runDynamicCase(paths, 1, "SC2", options);
            results.SC3 = runDynamicCase(paths, 2, "SC3", options);
            saveSummary(paths.resultsDir, results);

        otherwise
            % Da duoc rang buoc boi mustBeMember trong khoi arguments.
    end
end

%% =========================================================================
%  PHAN 2: DINH VI DUONG DAN & XAY DUNG TU DIEN THONG SO (.SLDD)
%  =========================================================================

function paths = resolvePaths(customModelName)
%resolvePaths Tu dong nhan dien cau truc goi doc lap (R2023a) hoac du an .prj.

    scriptDir = string(fileparts(mfilename("fullpath")));
    [parentDir, folderName] = fileparts(scriptDir);

    if strcmpi(folderName, "scripts") && isfolder(fullfile(parentDir, "models"))
        rootDir = string(parentDir);
        modelDir = fullfile(rootDir, "models");
        dataDir = fullfile(rootDir, "data");
        resultsDir = fullfile(rootDir, "work", "results");
    else
        rootDir = scriptDir;
        modelDir = scriptDir;
        dataDir = scriptDir;
        resultsDir = fullfile(scriptDir, "results");
    end

    if strlength(customModelName) > 0
        [~, modelName] = fileparts(customModelName);
        modelFile = fullfile(modelDir, modelName + ".slx");
    else
        [modelName, modelFile] = detectDefaultModel(modelDir);
    end

    paths = struct( ...
        rootDir=rootDir, ...
        modelDir=modelDir, ...
        dataDir=dataDir, ...
        resultsDir=resultsDir, ...
        ddFile=fullfile(dataDir, "turbine_params_ngohuyvu.sldd"), ...
        modelName=string(modelName), ...
        modelFile=string(modelFile));
end

function [modelName, modelFile] = detectDefaultModel(modelDir)
%detectDefaultModel Uu tien ban co bu phu hop trong thu muc hien hanh.

    candidates = [ ...
        "TurbineEmulator_SpeedControl_datn_ngohuyvu_Compensated", ...
        "TurbineEmulator_SpeedControl_datn_ngohuyvu_Compensated_R2023a", ...
        "TurbineEmulator_SpeedControl_datn_ngohuyvu"];

    for k = 1:numel(candidates)
        candidatePath = fullfile(modelDir, candidates(k) + ".slx");
        if isfile(candidatePath)
            modelName = candidates(k);
            modelFile = candidatePath;
            return
        end
    end

    slxFiles = dir(fullfile(modelDir, "*.slx"));
    if isempty(slxFiles)
        error("TurbineEmulator:ModelNotFound", ...
            "Khong tim thay file .slx trong thu muc: %s", modelDir);
    end

    [~, nameOnly] = fileparts(slxFiles(1).name);
    modelName = string(nameOnly);
    modelFile = string(fullfile(modelDir, slxFiles(1).name));
end

function addedPaths = ensureSearchPaths(paths)
%ensureSearchPaths Them tam thoi modelDir va dataDir vao MATLAB path neu chua co.

    requiredDirs = unique([paths.rootDir, paths.modelDir, paths.dataDir], "stable");
    currentPathList = split(string(path()), string(pathsep()));
    addedPaths = strings(0, 1);

    for k = 1:numel(requiredDirs)
        dirPath = requiredDirs(k);
        if isfolder(dirPath) && ~any(strcmpi(currentPathList, dirPath))
            addpath(char(dirPath));
            addedPaths(end + 1, 1) = dirPath; %#ok<AGROW>
        end
    end
end

function restoreSearchPaths(addedPaths)
%restoreSearchPaths Khoi phuc MATLAB path sau khi ham ket thuc.

    for k = 1:numel(addedPaths)
        if isfolder(addedPaths(k))
            rmpath(char(addedPaths(k)));
        end
    end
end

function ensureDictionary(ddFile, forceRebuild)
%ensureDictionary Mo kiem tra .sldd; tu dong tao lai neu thieu hoac lech phien ban.

    if forceRebuild || ~isfile(ddFile)
        buildDictionary(ddFile);
        return
    end

    openPaths = string(Simulink.data.dictionary.getOpenDictionaryPaths("turbine_params_ngohuyvu.sldd"));
    if any(strcmpi(openPaths, ddFile))
        return
    end
    if ~isempty(openPaths)
        Simulink.data.dictionary.closeAll("turbine_params_ngohuyvu.sldd", "-discard");
    end

    try
        dd = Simulink.data.dictionary.open(char(ddFile));
        close(dd);
    catch
        fprintf("File .sldd lech phien ban MATLAB -> dang tao lai tu dong...\n");
        buildDictionary(ddFile);
    end
end

function buildDictionary(ddFile)
%buildDictionary Tao day du 7 nhom thong so trong turbine_params_ngohuyvu.sldd.

    ddFolder = fileparts(ddFile);
    if ~isfolder(ddFolder)
        mkdir(ddFolder);
    end

    Simulink.data.dictionary.closeAll("-discard");
    if isfile(ddFile)
        delete(ddFile);
    end

    dd = Simulink.data.dictionary.create(char(ddFile));
    sec = getSection(dd, "Design Data");

    % --- 1. Turbine gio truc dung Savonius (Bang 3.1 & 3.2) ---
    addEntry(sec, "Tur_R",      0.24);        % Ban kinh canh [m]
    addEntry(sec, "Tur_H",      2.08);        % Chieu cao canh [m] (A = 2*R*H = 0.9984 m^2)
    addEntry(sec, "Tur_Rho",    1.225);       % Khoi luong rieng khong khi [kg/m^3]
    addEntry(sec, "Tur_Cp_C1",  0.16);
    addEntry(sec, "Tur_Cp_C2",  38.0);
    addEntry(sec, "Tur_Cp_C4",  21.0);
    addEntry(sec, "Tur_Cp_C5",  -3.0);
    addEntry(sec, "Tur_Cp_C6",  0.011);
    addEntry(sec, "Tur_LamMin", 0.4);         % Gioi han duoi TSR [-]
    addEntry(sec, "Tur_LamMax", 1.75);        % Gioi han tren TSR [-]
    addEntry(sec, "Tur_Wmin",   0.1);         % Bao ve chia 0 toc do turbine [rad/s]
    addEntry(sec, "Tur_Wmax",   100.0);       % Toc do toi da turbine [rad/s]
    addEntry(sec, "Tur_J",      0.018);       % Momen quan tinh ao turbine [kg*m^2]
    addEntry(sec, "Tur_Gear",   12000 / 575); % Ty so truyen ao (~20.87)
    addEntry(sec, "Tur_Beta",   0.0);         % Goc dat canh co dinh [deg]

    % --- 2. Kich ban toc do gio ---
    % Wind_Case: 1 = gio co dinh 8 m/s (SC2), 2 = gio bac thang 7->9->12->9->8 m/s (SC3)
    addEntry(sec, "Wind_Case",  2);
    addEntry(sec, "Wind_V_nom", 8.0);
    addEntry(sec, "Wind_V_low", 7.0);
    addEntry(sec, "Wind_T_bp",  [0, 2.29, 2.30, 3.79, 3.80, 5.29, 5.30, 6.79, 6.80, 8.30]);
    addEntry(sec, "Wind_V_bp",  [7.0, 7.0, 9.0, 9.0, 12.0, 12.0, 9.0, 9.0, 8.0, 8.0]);

    % --- 3. Hai dong co DC 775 noi dong truc (ban ton hao thap <5%, 12,000 rpm @ 24 V) ---
    motorInertia = 7.1e-5;                        % Quan tinh 1 dong co DC 775 [kg*m^2]
    motorKt = 24.0 / (12000 * 2 * pi / 60);       % 0.019099 [N*m/A = V*s/rad]
    addEntry(sec, "Mot_Ra",  0.08);           % Dien tro phan ung dong co I [Ohm] (~5% tong ton hao)
    addEntry(sec, "Mot2_Ra", 0.08);           % Dien tro phan ung may phat II [Ohm]
    addEntry(sec, "Mot_La",  0.02);           % Dien cam phan ung [H]
    addEntry(sec, "Mot_Kt",  motorKt);
    addEntry(sec, "Mot_Ke",  motorKt);
    addEntry(sec, "Mot_J1",  motorInertia);
    addEntry(sec, "Mot_J2",  motorInertia);
    addEntry(sec, "Mot_Bm",  0.0);            % Ma sat nhot dua qua bang tra K
    addEntry(sec, "Mot_Tf",  0.0);            % Ma sat tinh dua qua bang tra K
    addEntry(sec, "Mot_Vdc", 24.0);           % Nguon DC bus cau H [V]
    addEntry(sec, "Mot_Fsw", 10000);          % Tan so bam xung cau H [Hz]

    % --- 4. Hai mach vong PI (vong dong fcc = 1000 Hz khop Ra = 0.08, vong toc do 100 Hz) ---
    omegaCurrent = 2 * pi * 1000;
    addEntry(sec, "Ctrl_Kpc",       0.02 * omegaCurrent);  % 125.66
    addEntry(sec, "Ctrl_Kic",       0.08 * omegaCurrent);  % 502.65
    addEntry(sec, "Ctrl_Kps",       2.3358);
    addEntry(sec, "Ctrl_Kis",       293.53);
    addEntry(sec, "Ctrl_IaMax",     15.0);    % Gioi han dong phan ung [A]
    addEntry(sec, "Ctrl_VaMax",     24.0);    % Gioi han dien ap dat [V]
    addEntry(sec, "Ctrl_WrefStart", 400.0);   % Toc do khoi dong [rad/s]
    addEntry(sec, "Ctrl_WrefMax",   1250.0);  % Gioi han toc do tren [rad/s]
    addEntry(sec, "Ctrl_TswStart",  0.5);     % Moc chuyen sang gia lap turbine [s]
    addEntry(sec, "Ctrl_TswMppt",   0.8);     % Moc bat MPPT [s]

    % --- 5. Bo bien doi Boost (200 uH, 2200 uF, 40 kHz) & Bus ac quy 48 V ---
    addEntry(sec, "Bst_L",       2e-4);       % Dien cam Boost [H]
    addEntry(sec, "Bst_C",       2200e-6);    % Tu loc dau ra [F]
    addEntry(sec, "Bst_R1",      6.0);        % Tai dien tro goc cho ban chua bu [Ohm]
    addEntry(sec, "Bst_R2",      15.0);       % Tai dien tro phu [Ohm]
    addEntry(sec, "Bst_Vbatt",   48.0);       % Dien ap bus ac quy 48 V [V]
    addEntry(sec, "Bst_Rbatt",   0.1);        % Noi tro cum ac quy 48 V [Ohm]
    addEntry(sec, "Bst_Rbleed",  1e6);        % Dien tro xa nhe Load1 [Ohm]
    addEntry(sec, "Bst_Fsw",     5000);       % Tan so PWM goc [Hz]
    addEntry(sec, "Bst_Ts",      2.5e-6);     % Buoc trich mau powergui [s] (1 LSB PWM 4 kHz = 0.01)
    addEntry(sec, "Mean_Freq",   1000);       % Tan so trung binh hoa [Hz]
    addEntry(sec, "Mppt_Dinit",  0.77);
    addEntry(sec, "Mppt_Dstart", 0.77);
    addEntry(sec, "Mppt_Step",   0.025);
    addEntry(sec, "Mppt_Ts",     1e-4);
    addEntry(sec, "Mppt_Tupd",   0.25);
    addEntry(sec, "Mppt_Tstart", 0.8);
    addEntry(sec, "Mppt_Dmin",   0.10);
    addEntry(sec, "Mppt_Dmax",   0.90);
    addEntry(sec, "Mppt_dPth",   1.0);

    % --- 6. Bang tra 2 chieu bu ton hao mo-men K(w_m, |Te_gen|) (ma sat thap <1.5%) ---
    addEntry(sec, "Lut_Wbp",  [200 300 400 500 600 700 800 900 1000 1100 1200 1300]);
    addEntry(sec, "Lut_Tebp", [0.02 0.04 0.06 0.08 0.10 0.12 0.14 0.16]);
    kOrig = [ ...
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
        2.4606 1.5466 1.3512 1.2578 1.2169 1.1722 1.1408 1.1094];
    addEntry(sec, "Lut_Ktable", round(1.0 + 0.06 * (kOrig - 1.0), 4));

    % --- 7. Thong so bo sung cho ban co bu mo-men & cong suat ---
    addEntry(sec, "Bst_Vf",         0.80);    % Sut ap thuan diode Boost [V]
    addEntry(sec, "Bst_Kd",         0.011);   % Dien tro ao khong ton hao (droop Boost) [1/A]
    addEntry(sec, "Ctrl_WrefRate",  1200.0);  % Gioi han doc khoi dong mem [rad/s^2]
    addEntry(sec, "Ctrl_TffGain",   1.0);     % He so bu thuan mo-men tai [-]
    addEntry(sec, "Bst_Fsw_Comp",   40000);   % Tan so PWM Boost 40 kHz (khop Muc 4.1) [Hz]
    addEntry(sec, "Mppt_Step_Comp", 0.02);    % Buoc duty khop do phan giai 2.0% [-]
    addEntry(sec, "Comp_TauF",      0.005);   % Hang so loc phan hoi mo-men tai [s]

    saveChanges(dd);
    close(dd);
    fprintf("Da tao file thong so: %s\n", ddFile);
end

function openSimulinkModel(modelFile, modelName)
%openSimulinkModel Mo cua so Simulink va can khung nhin toan so do.

    open_system(char(modelFile));
    set_param(char(modelName), "ZoomFactor", "FitSystem");
    fprintf("Da mo mo hinh Simulink: %s\n", modelFile);
end

%% =========================================================================
%  PHAN 3: CHAY CAC KICH BAN MO PHONG (SC1, SC2, SC3)
%  =========================================================================

function sc1 = runSC1(paths, options)
%runSC1 Tinh va ve dac tinh tinh Savonius (Cp-lambda, Pm-omega, Tt-omega).

    fprintf("\n=== SC1: Dac tinh tinh Turbine Savonius (V = 7, 8, 8.5, 9 m/s) ===\n");
    radius = 0.24;
    height = 2.08;
    rho = 1.225;
    sweptArea = 2 * radius * height;
    gearRatio = 12000 / 575;

    lambdaVec = linspace(0.4, 1.75, 1000);
    cpVec = computeSavoniusCp(lambdaVec);
    [cpMax, idxMax] = max(cpVec);
    lambdaOpt = lambdaVec(idxMax);
    kOpt = 0.5 * rho * sweptArea * cpMax * (radius / (lambdaOpt * gearRatio))^3;

    windSpeeds = [7.0, 8.0, 8.5, 9.0];
    peakPower = zeros(size(windSpeeds));
    optSpeed = zeros(size(windSpeeds));

    for k = 1:numel(windSpeeds)
        windV = windSpeeds(k);
        optSpeed(k) = lambdaOpt * windV / radius * gearRatio;
        peakPower(k) = 0.5 * rho * sweptArea * windV^3 * cpMax;
        fprintf("  V = %4.1f m/s -> w_m,opt = %5.1f rad/s | P_m,max = %5.2f W | C_p,max = %.4f\n", ...
            windV, optSpeed(k), peakPower(k), cpMax);
    end

    sc1 = struct( ...
        Passed=true, ...
        CpMax=cpMax, ...
        LambdaOpt=lambdaOpt, ...
        Kopt=kOpt, ...
        WindSpeeds=windSpeeds, ...
        OptSpeedRadS=optSpeed, ...
        PeakPowerW=peakPower);

    if options.ShowPlots || options.SavePlots
        plotSC1(lambdaVec, cpVec, sc1, radius, sweptArea, rho, gearRatio, paths.resultsDir, options);
    end
end

function cp = computeSavoniusCp(lambda)
%computeSavoniusCp Cong thuc he so cong suat khi dong Savonius (Bang 3.2).

    lamClamped = max(0.4, min(1.75, lambda));
    invLam = (1 ./ lamClamped) - 0.035;
    cp = max(0, 0.16 * (38 * invLam - 21) .* exp(-3 * invLam) + 0.011 * lamClamped);
end

function res = runDynamicCase(paths, windCase, label, options)
%runDynamicCase Chay mo phong dong (SC2 hoac SC3) bang Simulink.SimulationInput.

    fprintf("\n=== %s: Chay mo phong vong kin (Wind_Case = %d, StopTime = %.1f s) ===\n", ...
        label, windCase, options.StopTime);

    if ~bdIsLoaded(char(paths.modelName))
        load_system(char(paths.modelFile));
    end

    simIn = Simulink.SimulationInput(char(paths.modelName));
    simIn = simIn.setModelParameter("StopTime", num2str(options.StopTime));
    simIn = simIn.setVariable("Wind_Case", windCase);
    if windCase == 2
        % Ghi de truc tiep tren SimulationInput de khong bi dinh cache .sldd cu dang mo san
        simIn = simIn.setVariable("Wind_T_bp", [0, 2.29, 2.30, 3.79, 3.80, 5.29, 5.30, 6.79, 6.80, 8.30]);
        simIn = simIn.setVariable("Wind_V_bp", [7.0, 7.0, 9.0, 9.0, 12.0, 12.0, 9.0, 9.0, 8.0, 8.0]);
    end

    tStart = tic;
    simOut = sim(simIn);
    elapsedSec = toc(tStart);

    traces = extractSignals(simOut.logsout);
    res = computeMetrics(traces, windCase, elapsedSec);

    printDynamicSummary(label, res);
    if windCase == 2 && traces.Vm.t(end) >= 8.2
        printStepTable48V(traces);
    end

    if options.ShowPlots || options.SavePlots
        plotDynamic(traces, label, res, paths.resultsDir, options);
    end
end

function traces = extractSignals(logsout)
%extractSignals Trich xuat cac tin hieu da log thanh struct dong nhat (t, y).

    signalNames = [ ...
        "Vm", "w_m", "w_ref", "w_ref_rl", "Pm", "Te", "Cp", ...
        "K_lut", "Ia_1", "Te_gen", "Vout", "Pout", "P_comp", "D_mppt", ...
        "Vin_Boost", "Iin_Boost", "Iout_Boost"];

    traces = struct();
    for k = 1:numel(signalNames)
        sigName = signalNames(k);
        elem = logsout.find(char(sigName));
        if isempty(elem)
            continue
        end
        if isa(elem, "Simulink.SimulationData.Dataset")
            if elem.numElements == 0
                continue
            end
            % Neu co nhieu tin hieu trung ten (VD: raw vs Mean), chon tin hieu da trung binh hoa
            pickIdx = elem.numElements;
            val = elem.get(pickIdx).Values;
        else
            val = elem.Values;
        end
        traces.(sigName) = struct(t=val.Time(:), y=double(val.Data(:)));
    end
end

function metrics = computeMetrics(traces, windCase, elapsedSec)
%computeMetrics Tinh chi tieu dinh luong (do sut, hieu suat Cp, cong suat).

    tSteady = 3.0;
    wmSS = traces.w_m.y(traces.w_m.t >= tSteady);
    pmSS = traces.Pm.y(traces.Pm.t >= tSteady);
    cpSS = traces.Cp.y(traces.Cp.t >= tSteady);
    poutSS = traces.Pout.y(traces.Pout.t >= tSteady);
    voutSS = traces.Vout.y(traces.Vout.t >= tSteady);
    dutySS = traces.D_mppt.y(traces.D_mppt.t >= tSteady);
    kSS = traces.K_lut.y(traces.K_lut.t >= tSteady);

    if isfield(traces, "P_comp")
        pcompMean = mean(traces.P_comp.y(traces.P_comp.t >= tSteady));
    else
        pcompMean = NaN;
    end

    speedSag = max(wmSS) - min(wmSS);
    pmMean = mean(pmSS);
    pmPeak = max(traces.Pm.y(traces.Pm.t >= 2.0));
    cpMean = mean(cpSS);
    poutMean = mean(poutSS);
    poutPeak = max(traces.Pout.y(traces.Pout.t >= 2.0));

    if windCase == 1
        isPassed = (cpMean >= 0.152) && (pmMean >= 47.5) && (mean(voutSS) >= 47.5) && (mean(dutySS) <= 0.833);
    else
        isPassed = (pmPeak >= 150.0) && (mean(voutSS) >= 47.5) && (max(dutySS) <= 0.833);
    end

    metrics = struct( ...
        Passed=isPassed, ...
        ElapsedSec=elapsedSec, ...
        SpeedMean=mean(wmSS), ...
        SpeedPeak=max(traces.w_m.y(traces.w_m.t >= 2.0)), ...
        SpeedSag=speedSag, ...
        PmMean=pmMean, ...
        PmPeak=pmPeak, ...
        PcompMean=pcompMean, ...
        CpMean=cpMean, ...
        CpMin=min(cpSS), ...
        PoutMean=poutMean, ...
        PoutPeak=poutPeak, ...
        VoutMean=mean(voutSS), ...
        DutyMean=mean(dutySS), ...
        KMean=mean(kSS));
end

function printDynamicSummary(label, m)
%printDynamicSummary In bang tom tat ket qua mo phong ra Command Window.

    fprintf("  [%s] Thoi gian chay: %.1f s | Danh gia: %s\n", ...
        label, m.ElapsedSec, string(m.Passed));
    fprintf("  Toc do w_m     : TB = %.1f rad/s | Dinh = %.1f rad/s | Do sut = %.2f rad/s\n", ...
        m.SpeedMean, m.SpeedPeak, m.SpeedSag);
    fprintf("  Cong suat co   : P_m TB = %.2f W (dinh %.2f W) | P_comp TB = %.2f W\n", ...
        m.PmMean, m.PmPeak, m.PcompMean);
    fprintf("  Hieu suat Cp   : TB = %.4f (min = %.4f) | K TB = %.3f\n", ...
        m.CpMean, m.CpMin, m.KMean);
    fprintf("  Dau ra Boost   : P_out TB = %.2f W (dinh %.2f W) | V_out TB = %.2f V | D = %.3f\n", ...
        m.PoutMean, m.PoutPeak, m.VoutMean, m.DutyMean);
end

function printStepTable48V(traces)
%printStepTable48V In bang ket qua tung bac gio 7->9->12->9->8 m/s (SC3).

    wins = [1.8 2.25; 3.3 3.75; 4.8 5.25; 6.3 6.75; 7.8 8.25];
    fprintf("\n  --- Bang tong hop tung bac gio (DC 775 12,000 rpm | Cau H 24 V | G = 20.87 | Bus 48 V) ---\n");
    fprintf("  Gio[m/s] | wm[rad/s](rpm) | VinB[V] | Vout[V] | IinB[A] | Iout[A] | Duty[%%] | Pm[W] | Pout[W] | Cp\n");
    for k = 1:size(wins, 1)
        t1 = wins(k, 1);
        t2 = wins(k, 2);
        windVal = meanWindow(traces.Vm, t1, t2);
        wm = meanWindow(traces.w_m, t1, t2);
        vinB = meanWindow(traces.Vin_Boost, t1, t2);
        vout = meanWindow(traces.Vout, t1, t2);
        iinB = meanWindow(traces.Iin_Boost, t1, t2);
        iout = meanWindow(traces.Iout_Boost, t1, t2);
        duty = meanWindow(traces.D_mppt, t1, t2) * 100;
        pm = meanWindow(traces.Pm, t1, t2);
        pout = meanWindow(traces.Pout, t1, t2);
        cp = meanWindow(traces.Cp, t1, t2);
        fprintf("  %6.1f   | %6.1f (%5.0f) | %6.2f  | %6.2f  | %6.2f  | %6.2f  | %5.1f%%  | %5.1f | %6.1f  | %.4f\n", ...
            windVal, wm, wm * 60 / (2 * pi), vinB, vout, iinB, iout, duty, pm, pout, cp);
    end
end

function val = meanWindow(sig, t1, t2)
%meanWindow Tinh gia tri trung binh tin hieu trong cua so [t1, t2].

    mask = (sig.t >= t1) & (sig.t <= t2);
    val = mean(sig.y(mask));
end

function saveSummary(resultsDir, results)
%saveSummary Luu struct tong hop ket qua vao thu muc results/.

    if ~isfolder(resultsDir)
        mkdir(resultsDir);
    end
    save(fullfile(resultsDir, "emulator_results.mat"), "results");
    fprintf("\nDa luu tong hop ket qua tai: %s\n", ...
        fullfile(resultsDir, "emulator_results.mat"));
end

%% =========================================================================
%  PHAN 4: VE VA XUAT DO THI (TILEDLAYOUT / NEXTTILE)
%  =========================================================================

function plotSC1(lambdaVec, cpVec, sc1, radius, sweptArea, rho, gearRatio, resultsDir, options)
%plotSC1 Ve bo 3 do thi dac tinh tinh Savonius va quy dao P_opt = K_opt*w^3.

    visMode = ternaryString(options.ShowPlots, "on", "off");
    fig = figure(Visible=visMode, Position=[80, 100, 1140, 400], Color="w");
    tiledlayout(1, 3, TileSpacing="compact", Padding="compact");

    nexttile;
    plot(lambdaVec, cpVec, LineWidth=1.8);
    hold on;
    grid on;
    plot(sc1.LambdaOpt, sc1.CpMax, "ro", MarkerFaceColor="r");
    xline(sc1.LambdaOpt, "--", HandleVisibility="off");
    xlabel("\lambda [-]");
    ylabel("C_p [-]");
    title(sprintf("(a) C_p(\\lambda) — max %.4f @ %.2f", sc1.CpMax, sc1.LambdaOpt));

    nexttile;
    hold on;
    grid on;
    for k = 1:numel(sc1.WindSpeeds)
        windV = sc1.WindSpeeds(k);
        wmVec = lambdaVec * windV / radius * gearRatio;
        pmVec = 0.5 * rho * sweptArea * windV^3 * cpVec;
        plot(wmVec, pmVec, LineWidth=1.6, DisplayName=sprintf("V = %.1f m/s", windV));
    end
    wmLine = linspace(400, 960, 200);
    plot(wmLine, sc1.Kopt * wmLine.^3, "g--", LineWidth=1.7, DisplayName="P_{opt} = K_{opt}\omega_m^3");
    xlabel("\omega_m [rad/s]");
    ylabel("P_m [W]");
    title("(b) P_m(\omega_m) & quy dao MPP");
    legend(Location="northwest");

    nexttile;
    hold on;
    grid on;
    for k = 1:numel(sc1.WindSpeeds)
        windV = sc1.WindSpeeds(k);
        wtVec = lambdaVec * windV / radius;
        ttVec = (0.5 * rho * sweptArea * windV^3 * cpVec) ./ wtVec;
        plot(wtVec * gearRatio, ttVec, LineWidth=1.6, DisplayName=sprintf("V = %.1f m/s", windV));
    end
    xlabel("\omega_m [rad/s]");
    ylabel("T_t [N\cdotm]");
    title("(c) Mo-men T_t(\omega_m)");
    legend(Location="northeast");

    finalizeFigure(fig, resultsDir, "SC1_TurbineCharacteristics.png", options);
end

function plotDynamic(traces, label, metrics, resultsDir, options)
%plotDynamic Ve 6 do thi co-dien tong hop cho SC2 hoac SC3.

    visMode = ternaryString(options.ShowPlots, "on", "off");
    fig = figure(Visible=visMode, Position=[80, 60, 1140, 740], Color="w");
    tl = tiledlayout(3, 2, TileSpacing="compact", Padding="compact");
    title(tl, sprintf("%s — w_m=%.1f rad/s (sag=%.2f) | P_m=%.2f W | C_p=%.4f | P_{out}=%.2f W", ...
        label, metrics.SpeedMean, metrics.SpeedSag, metrics.PmMean, metrics.CpMean, metrics.PoutMean), ...
        FontWeight="bold");

    % (1) Toc do truc
    nexttile;
    hold on;
    grid on;
    if isfield(traces, "w_ref_rl")
        plot(traces.w_ref_rl.t, traces.w_ref_rl.y, "--", LineWidth=1.4, DisplayName="\omega_{ref,rl}");
    else
        plot(traces.w_ref.t, traces.w_ref.y, "--", LineWidth=1.4, DisplayName="\omega_{ref}");
    end
    plot(traces.w_m.t, traces.w_m.y, "-", LineWidth=1.6, DisplayName="\omega_m");
    ylabel("\omega [rad/s]");
    title("(a) Toc do truc dong co");
    legend(Location="southeast");

    % (2) Cong suat co & cong suat bu
    nexttile;
    hold on;
    grid on;
    plot(traces.Pm.t, traces.Pm.y, "-", LineWidth=1.6, DisplayName="P_m (turbine)");
    if isfield(traces, "P_comp")
        plot(traces.P_comp.t, traces.P_comp.y, "--", LineWidth=1.4, DisplayName="P_{comp} (bu)");
    end
    plot(traces.Pout.t, traces.Pout.y, "-", LineWidth=1.5, DisplayName="P_{out} (tai)");
    ylim([0, max(70, ceil(max(traces.Pm.y) * 1.15 / 10) * 10)]);
    ylabel("Cong suat [W]");
    title("(b) P_m, P_{comp} va P_{out}");
    legend(Location="southeast");

    % (3) He so cong suat Cp
    nexttile;
    plot(traces.Cp.t, traces.Cp.y, "-", LineWidth=1.6);
    grid on;
    yline(0.1541, "--", HandleVisibility="off");
    ylabel("C_p [-]");
    ylim([0, 0.175]);
    title("(c) He so cong suat khi dong C_p");

    % (4) Dien ap dau ra Boost Vout
    nexttile;
    plot(traces.Vout.t, traces.Vout.y, "-", LineWidth=1.6);
    grid on;
    ylabel("V_{out} [V]");
    title("(d) Dien ap dau ra Boost V_{out}");

    % (5) Dong phan ung Ia1
    nexttile;
    plot(traces.Ia_1.t, traces.Ia_1.y, "-", LineWidth=1.4);
    grid on;
    yline(15.0, "--", HandleVisibility="off");
    xlabel("Thoi gian [s]");
    ylabel("I_{a1} [A]");
    title("(e) Dong phan ung dong co I");

    % (6) Chu ky nhiem vu D_mppt
    nexttile;
    stairs(traces.D_mppt.t, traces.D_mppt.y, "-", LineWidth=1.6);
    grid on;
    xlabel("Thoi gian [s]");
    ylabel("Duty D [-]");
    title("(f) Chu ky nhiem vu D_{MPPT}");

    finalizeFigure(fig, resultsDir, label + "_Results.png", options);
end

function finalizeFigure(fig, resultsDir, fileName, options)
%finalizeFigure Xuat PNG neu SavePlots=true va dong cua so neu an.

    if options.SavePlots
        if ~isfolder(resultsDir)
            mkdir(resultsDir);
        end
        outFile = fullfile(resultsDir, fileName);
        exportgraphics(fig, char(outFile), Resolution=180);
        fprintf("  Da xuat do thi: %s\n", outFile);
    end
    if ~options.ShowPlots
        close(fig);
    end
end

function out = ternaryString(cond, trueVal, falseVal)
%ternaryString Chon chuoi theo dieu kien logic.

    if cond
        out = trueVal;
    else
        out = falseVal;
    end
end

%% =========================================================================
%  PHAN 5: KIEM THU NHANH TU DONG (CP, LUT 2D, MPPT PSF-P&O)
%  =========================================================================

function report = runSelfTests(paths)
%runSelfTests Kiem tra 3 thanh phan cot loi khong can chay mo phong 10 s.

    fprintf("\n=== KIEM THU NHANH THUAT TOAN (3 BAI TEST) ===\n");

    % Test 1: Dac tinh Cp(lambda) khop Bang 3.2
    lam = 0.4:0.005:1.75;
    cp = computeSavoniusCp(lam);
    [cpMax, idx] = max(cp);
    pm8 = 0.5 * 1.225 * (2 * 0.24 * 2.08) * 8^3 * cpMax;
    assert(abs(cpMax - 0.1541) < 5e-4, "Cp_max lech chuan Bang 3.2");
    assert(abs(lam(idx) - 1.10) < 0.02, "lambda_opt lech chuan");
    assert(abs(pm8 - 48.24) < 0.2, "Pm(8 m/s) lech chuan");
    fprintf("  [PASS] Test 1: Cp_max = %.4f @ lambda = %.2f (Pm8 = %.2f W)\n", ...
        cpMax, lam(idx), pm8);

    % Test 2: Bang tra 2D K(w_m, |Te_gen|) kep bien an toan (Bang 3.6)
    dd = Simulink.data.dictionary.open(char(paths.ddFile));
    cleanupDD = onCleanup(@() close(dd));
    sec = getSection(dd, "Design Data");
    wBp = getValue(getEntry(sec, "Lut_Wbp"));
    teBp = getValue(getEntry(sec, "Lut_Tebp"));
    kTable = getValue(getEntry(sec, "Lut_Ktable"));
    lutInterp = griddedInterpolant({wBp, teBp}, kTable, "linear", "nearest");

    assert(abs(lutInterp(700, abs(-0.06)) - kTable(6, 3)) < 1e-4, "LUT sai tai (700, 0.06)");
    assert(abs(lutInterp(2500, 0.50) - kTable(end, end)) < 1e-4, "LUT khong kep bien tren");
    assert(abs(lutInterp(50, 0.001) - kTable(1, 1)) < 1e-4, "LUT khong kep bien duoi");
    fprintf("  [PASS] Test 2: Bang tra 2D K noi suy & kep bien chinh xac\n");

    % Test 3: Thuat toan MPPT P&O (MATLAB Function3) trong mo hinh .slx
    testMpptBlock(paths);
    fprintf("  [PASS] Test 3: MPPT P&O (dP*dVrec, Bus 48 V) hoi tu & dao dong quanh D ~ 0.73\n");

    report = struct(Passed=true, NumPassed=3, NumTotal=3);
end

function testMpptBlock(paths)
%testMpptBlock Trich ma nguon MATLAB Function3 va kiem thu doc lap trong 0.5 s.

    wasLoaded = bdIsLoaded(char(paths.modelName));
    if ~wasLoaded
        load_system(char(paths.modelFile));
        cleanupSrc = onCleanup(@() close_system(char(paths.modelName), 0));
    end

    rt = sfroot();
    chartPath = char(paths.modelName + "/Bộ điều khiển MPPT P&O1/MATLAB Function3");
    srcChart = rt.find("-isa", "Stateflow.EMChart", "Path", chartPath);
    assert(~isempty(srcChart), "Khong tim thay MATLAB Function3 trong mo hinh.");

    harness = "tmp_mppt_selfcheck";
    if bdIsLoaded(char(harness))
        close_system(char(harness), 0);
    end
    new_system(char(harness));
    cleanupHarness = onCleanup(@() close_system(char(harness), 0));

    add_block("simulink/User-Defined Functions/MATLAB Function", char(harness + "/MPPT"));
    add_block("simulink/User-Defined Functions/MATLAB Function", char(harness + "/Plant"));
    add_block("simulink/Discrete/Unit Delay", char(harness + "/Z1"), ...
        "InitialCondition", "0.77", "SampleTime", "1e-4");
    add_block("simulink/Sources/Digital Clock", char(harness + "/Clk"), "SampleTime", "1e-4");
    add_block("simulink/Sinks/Out1", char(harness + "/D_out"));

    chMppt = rt.find("-isa", "Stateflow.EMChart", "Path", char(harness + "/MPPT"));
    chMppt.Script = srcChart.Script;

    chPlant = rt.find("-isa", "Stateflow.EMChart", "Path", char(harness + "/Plant"));
    chPlant.Script = buildMpptTestPlantScript();

    add_line(char(harness), "Z1/1", "Plant/1");
    add_line(char(harness), "Clk/1", "Plant/2");
    add_line(char(harness), "Plant/1", "MPPT/1");
    add_line(char(harness), "Plant/2", "MPPT/2");
    add_line(char(harness), "Clk/1", "MPPT/3");
    add_line(char(harness), "Plant/3", "MPPT/4");
    add_line(char(harness), "MPPT/1", "Z1/1");
    add_line(char(harness), "MPPT/1", "D_out/1");

    set_param(char(harness), "SolverType", "Fixed-step", "FixedStep", "1e-4", "StopTime", "5.0");
    out = sim(Simulink.SimulationInput(char(harness)));

    t = out.yout{1}.Values.Time;
    duty = double(out.yout{1}.Values.Data(:));
    assert(all(isfinite(duty)), "Duty MPPT xuat hien NaN/Inf");
    assert(abs(mean(duty(t < 0.99)) - 0.77) < 1e-6, "Duty khoi tao truoc t=1.0 s sai");
    dSteady = duty(t >= 2.5);
    assert(abs(mean(dSteady) - 0.73) <= 0.015, "Duty xac lap khong hoi tu ve 0.73");
    assert(max(abs(duty - 0.77)) >= 0.015, "P&O khong dich chuyen khoi D_init");
end

function scriptText = buildMpptTestPlantScript()
%buildMpptTestPlantScript Mo hinh tinh gia lap dap ung Vrec & P_comp o 8 m/s (Bus 48 V).

    scriptText = sprintf([ ...
        'function [U, P, wm] = fcn(D, t)\n' ...
        'if t < 0.2\n' ...
        '    U = 48.07 * (1.0 - D);\n' ...
        '    P = 0.0;\n' ...
        '    wm = 400.0;\n' ...
        'else\n' ...
        '    wm = max(400.0, 762.7 - 1200.0 * (D - 0.73));\n' ...
        '    P = max(0.0, 48.24 * (1.0 - ((D - 0.73) / 0.20)^2));\n' ...
        '    U = 48.07 * (1.0 - D);\n' ...
        'end\n' ...
        'end\n']);
end
