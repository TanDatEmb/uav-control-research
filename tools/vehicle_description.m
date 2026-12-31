function d = vehicle_description()
%VEHICLE_DESCRIPTION What tools/vehicle_panel.m shows for the vehicle, read from config/ (issue #355).
%   d = vehicle_description() returns:
%     table     one row per value: name, group, label, unit, min, max, increment, source (the file the default comes from).
%               min and max are factors of the default (limits that the model can take), except the motor tilt and the command delay,
%               whose limits are those of models.loopSetup.
%     defaults  struct, one value per name (tilt_deg is 1x4)
%     sets      struct array of the sets that come with the model: label, changes (struct, only what differs from the defaults)
%     alloc     allocator parameters (config/alloc, profile and motor file) for the yaw gain of a tilt
%     rotor     p_rotor, for the hub positions and spin
%     g         gravity, m/s^2
%     controller_hover_thrust  MPC_THR_HOVER of the profile
%   No value is typed here: units and sources are text, every number comes from config/. Needs src and config/ on the path.
    body = rigid_body_params().rigid_body_params;
    motor = motor_params().motor_params;
    rotor = rotor_params();
    battery = battery_params().battery_params;
    pos = body.motor_pos_frd_m;
    def = struct("mass_kg", body.mass_kg, ...
        "inertia_xx_kg_m2", body.inertia_kg_m2(1, 1), "inertia_yy_kg_m2", body.inertia_kg_m2(2, 2), "inertia_zz_kg_m2", body.inertia_kg_m2(3, 3), ...
        "arm_length_m", hypot(pos(1, 1), pos(2, 1)), ...
        "thrust_coeff_n_s2", body.motor_thrust_coeff_n_s2, ...
        "lag_up_s", motor.time_constant_up_s, "lag_down_s", motor.time_constant_down_s, ...
        "command_delay_s", rotor.p_propulsion.command_delay_s, ...
        "tilt_deg", zeros(1, 4), ...
        "esc_current_max_a", rotor.p_propulsion.motor.esc_current_max_a, ...
        "battery_capacity_ah", battery.cell_capacity_ah);
    f = struct("low", 0.25, "high", 4);   % factors of the default for the limits
    rows = { ...
        "mass_kg", "Body", "Mass", "kg", f.low, f.high, NaN, "rigid_body_params.m"; ...
        "inertia_xx_kg_m2", "Body", "Inertia Ixx", "kg m^2", f.low, f.high, NaN, "rigid_body_params.m"; ...
        "inertia_yy_kg_m2", "Body", "Inertia Iyy", "kg m^2", f.low, f.high, NaN, "rigid_body_params.m"; ...
        "inertia_zz_kg_m2", "Body", "Inertia Izz", "kg m^2", f.low, f.high, NaN, "rigid_body_params.m"; ...
        "arm_length_m", "Body", "Arm length", "m", f.low, f.high, NaN, "rigid_body_params.m"; ...
        "thrust_coeff_n_s2", "Motors", "Thrust constant", "N s^2/rad^2", f.low, 3, NaN, "rigid_body_params.m"; ...   % above 3.4 the blade model of rotor_params has no profile drag left
        "lag_up_s", "Motors", "Motor lag, speeding up", "s", f.low, f.high, NaN, "motor_params.m"; ...
        "lag_down_s", "Motors", "Motor lag, slowing down", "s", f.low, f.high, NaN, "motor_params.m"; ...
        "command_delay_s", "Motors", "Command delay", "s", 0, 0.010, NaN, "rotor_params.m"; ...
        "tilt_deg", "Motors", "Motor tilt", "deg", 0, 5, NaN, "propulsion.motorAxes"; ...
        "esc_current_max_a", "Power", "ESC current limit", "A", f.low, f.high, NaN, "rotor_params.m"; ...
        "battery_capacity_ah", "Power", "Battery capacity", "A h", f.low, f.high, NaN, "battery_params.m"};
    d.table = cell2table(rows, "VariableNames", ["name", "group", "label", "unit", "min", "max", "increment", "source"]);
    d.table.locked = false(height(d.table), 1);   % a locked row is shown and cannot be changed
    d.table.note = repmat("", height(d.table), 1);
    d.table.note(d.table.name == "arm_length_m") = sprintf("Centre to motor. The inertia does not follow. Propellers overlap below %.3g m", ...
        sqrt(2) * rotor.p_propulsion.blade.radius_m);   % four hubs on a square: neighbours are sqrt(2) arms apart
    d.table.note(d.table.name == "thrust_coeff_n_s2") = "Thrust = constant x speed^2; the drag torque follows";
    d.table.note(d.table.name == "esc_current_max_a") = "Acts at motor level L1 only";
    d.table.note(d.table.name == "lag_up_s") = sprintf("At motor level L1 not slower than %.3g s (the motor's own)", vehicle_lag_limit(def));
    d.table.note(d.table.name == "tilt_deg") = "0 to 5 deg; the yaw gain is not changed unless asked";
    for i = 1:height(d.table)   % the two factor rows stay factors only where the limit is not absolute
        name = string(d.table.name(i));
        if ~any(name == ["command_delay_s", "tilt_deg"])
            d.table.min(i) = d.table.min(i) * max(def.(name));
            d.table.max(i) = d.table.max(i) * max(def.(name));
        end
    end
    d.defaults = def;
    lag = motor_params_lag_35ms().motor_params_lag_35ms;
    d.sets = struct("label", {"x500", "x500, motor lag 35 ms"}, "changes", {struct(), ...
        struct("lag_up_s", lag.time_constant_up_s, "lag_down_s", lag.time_constant_down_s, "command_delay_s", lag.command_delay_s)});
    alloc = feval("x500_corrected").x500_corrected;
    d.controller_hover_thrust = alloc.MPC_THR_HOVER;
    alloc = rmfield(alloc, "MPC_THR_HOVER");
    for source = {allocation_params().allocation_params, motor}
        for name = string(fieldnames(source{1}))'
            alloc.(name) = source{1}.(name);
        end
    end
    d.alloc = alloc;
    d.rotor = rotor.p_rotor;
    d.g = body.gravity_m_s2;
end
