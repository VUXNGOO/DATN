function shutdown_project()
%SHUTDOWN_PROJECT Clean up project caches/settings on close.

Simulink.fileGenControl('reset');
fprintf('[TurbineEmulator] Project closed.\n');
end
