% Project shortcut "Tune gains": the model with the tuning panel in front of it.
tune()

function tune()
    model = "uav_first_flight";
    if ~bdIsLoaded(model) || ~batchStartupOptionUsed
        file = fullfile(fileparts(fileparts(fileparts(mfilename("fullpath")))), "models", model + ".slx");
        if batchStartupOptionUsed, load_system(file); else, open_system(file); end
    end
    tuning_panel(model);
end
