% Project shortcut "Rebuild model": rebuild models/uav_first_flight.slx if it no longer matches its build script.
rebuild()

function rebuild()
    for task = ["dictionary", "model"]
        [failure, upToDate] = run_build_task(currentProject().RootFolder, task);
        if failure ~= ""
            error("shortcuts:build", "%s", failure);
        end
    end
    if upToDate
        disp("The model is up to date.");
    else
        disp("The model was compared with its build script. Open it again with ""Open model"".");
    end
end
