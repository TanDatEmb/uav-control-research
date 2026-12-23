% Project shortcut "Rebuild model": rebuild models/uav_first_flight.slx if it no longer matches its build script.
[build_failure, build_skipped] = run_build_task(currentProject().RootFolder, "model");
if build_failure ~= ""
    error("shortcuts:build", "%s", build_failure);
elseif build_skipped
    disp("The model is up to date.");
else
    disp("The model was compared with its build script. Open it again with ""Open model"".");
end
clear build_failure build_skipped
