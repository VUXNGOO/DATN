function startup_project()
%STARTUP_PROJECT Initialize TurbineEmulator MATLAB Project environment.
%   Do NOT call 'clear all' here (preserves currentProject handle).

proj = currentProject;
cacheDir = fullfile(proj.RootFolder, 'work');
codeGenDir = fullfile(proj.RootFolder, 'work', 'codegen');
if ~isfolder(cacheDir), mkdir(cacheDir); end
if ~isfolder(codeGenDir), mkdir(codeGenDir); end

Simulink.fileGenControl('set', ...
    'CacheFolder', cacheDir, ...
    'CodeGenFolder', codeGenDir, ...
    'createDir', true);

fprintf('[TurbineEmulator] Project ready: %s\n', proj.RootFolder);
fprintf('[TurbineEmulator] Active model:  %s\n', which('TurbineEmulator_SpeedControl_datn_ngohuyvu'));
end
