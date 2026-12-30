% Project shortcut "Vehicle configuration": set up mass, inertia, motor lag and tilt before a flight (issue #355).
% It opens the model if no model is open, then the panel; values come from config/ and the panel's saved sets.
model = "uav_first_flight";
if ~bdIsLoaded(model), load_system(fullfile(currentProject().RootFolder, "models", model + ".slx")); end
vehicle_panel(model);
