function D = setup_description()
%SETUP_DESCRIPTION What tools/setup_window.m can set: vehicle, controller and model levels, with their defaults (issue #405).
%   D.vehicle     tools/vehicle_description.m
%   D.controller  the description of the controller (tools/px4_tuning.m); its d.flight is empty, so a test step flies the motors of the
%                 vehicle in the window and not a motor lag of its own
%   D.parts       struct array, one per part of the model: part (field of tools/variant_sets.m), label, member (names of its
%                 enumeration in order), text (what each one is, in plain words). Motor and ESC change together: part "motor".
%   D.levelsets   struct array: label and levels (struct as tools/settings_now.m)
%   D.defaults    the state (tools/setup_state.m) of a model that was just opened
%   Needs src and config/ on the path.
    D.vehicle = vehicle_description();
    D.controller = px4_tuning();
    D.controller.flight = struct();
    rows = { ...
        "propeller", "Propeller", ["thrust only", "with rotor drag", "blade element", "tables over advance ratio"]; ...
        "motor", "Motor and ESC", ["speed lag", "DC motor and speed governor"]; ...
        "battery", "Battery", ["constant voltage", "resistance", "resistance and RC pair"]; ...
        "rotor_body", "Rotor on the body", ["reaction torque", "with rotor momentum"]; ...
        "body_aero", "Body drag", ["none", "drag area"]; ...
        "wind", "Wind", ["steady", "with turbulence"]; ...
        "atmosphere", "Air density", ["sea level", "changes with height"]; ...
        "airmode", "Airmode", ["off", "roll and pitch", "roll, pitch and yaw"]; ...
        "esc_status", "ESC telemetry", ["off", "on"]};
    sets = variant_sets();
    D.parts = struct("part", rows(:, 1)', "label", rows(:, 2)', "member", "", "text", rows(:, 3)');
    for i = 1:numel(D.parts)
        D.parts(i).member = string(enumeration(class(sets.x500_L0.(D.parts(i).part))))';
        assert(numel(D.parts(i).member) == numel(D.parts(i).text), "setup:levels", "%s has other levels than the window knows.", D.parts(i).part);
    end
    D.levelsets = struct("label", {"Simple", "Detailed", "Most detailed"}, "levels", {sets.x500_L0, sets.x500_L1, sets.x500_L2});
    gains = D.controller.defaults;
    gains.MPC_THR_HOVER = D.vehicle.controller_hover_thrust;   % the profile of a flight owns it
    D.defaults = struct("mission", struct("flight", "first_flight"), "vehicle", D.vehicle.defaults, "gains", gains, ...
        "levels", sets.x500_L0, "wanted", sets.x500_L0);
end
