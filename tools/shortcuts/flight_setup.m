% Project shortcut "Flight setup": the model with the window of vehicle, gains and model levels in front of it (issue #405).
setup()

function setup()
    model = "uav_first_flight";
    if ~bdIsLoaded(model) || ~batchStartupOptionUsed
        file = fullfile(fileparts(fileparts(fileparts(mfilename("fullpath")))), "models", model + ".slx");
        if batchStartupOptionUsed, load_system(file); else, open_system(file); end
    end
    setup_window(model);
end
