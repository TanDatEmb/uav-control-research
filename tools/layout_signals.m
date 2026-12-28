function [class, group] = layout_signals(name)
%LAYOUT_SIGNALS Class and port group of a signal name (ADR-0008 TC and I3), the one table the lint reads.
%   [class, group] = layout_signals(name) returns class "" and group NaN for a name that is not listed: the lint
%   reports that as a finding, so a new signal gets a row here in the PR that adds it.
%   class: setpoint (command too), estimate, status, physics, parameter, truth.
%   group, the order of ports of a subsystem (I3): 1 setpoint or main command, 2 position, 3 velocity,
%   4 acceleration, 5 attitude, 6 angular velocity, 7 status flag, 8 previous-step value, 9 value kept for logging.
%   A name ending in _prev has class of the signal without it and group 8; _groundtruth is class truth.
%   Suffixes _in, _out and _data of the old port names are read as the plain name.
    name = string(name);
    base = regexprep(name, "(_in|_out|_data)$", "");
    group = NaN; class = "";
    prev = endsWith(base, "_prev");
    if prev, base = extractBefore(base, strlength(base) - 4); end
    if endsWith(base, "_groundtruth")
        class = "truth"; group = 9;
        if prev, group = 8; end
        return
    end
    row = find(T0().name == base, 1);
    if isempty(row), return; end
    T = T0();
    class = T.class(row);
    group = T.group(row);
    if prev, group = 8; end
end

function t = T0()
    persistent cache
    if isempty(cache)
        r = [
            "trajectory_setpoint", "setpoint", "1"
            "vehicle_attitude_setpoint", "setpoint", "1"
            "mission_attitude_setpoint", "setpoint", "1"
            "rates_sp", "setpoint", "1"
            "torque_sp", "setpoint", "1"
            "thrust_sp", "setpoint", "1"
            "vel_sp", "setpoint", "1"
            "actuator_motors", "setpoint", "1"
            "actuator_outputs", "setpoint", "1"
            "control", "setpoint", "1"
            "vehicle_local_position", "estimate", "2"
            "vehicle_acceleration", "estimate", "4"
            "vehicle_attitude", "estimate", "5"
            "vehicle_angular_velocity", "estimate", "6"
            "hover_thrust_estimate", "estimate", "7"
            "actuator_armed", "status", "7"
            "offboard_control_mode", "status", "7"
            "vehicle_land_detected", "status", "7"
            "takeoff_status", "status", "7"
            "speed_up_m_s", "status", "7"
            "rate_landed", "status", "7"
            "in_contact", "status", "7"
            "armed", "status", "7"
            "phase", "status", "7"
            "saturated", "status", "7"
            "actuator_saturation", "status", "7"
            "sat_pos", "status", "7"
            "sat_neg", "status", "7"
            "torque_setpoint_achieved", "status", "7"
            "sequence_disarmed", "status", "7"
            "sequence_taken_off", "status", "7"
            "propeller_level_valid", "status", "7"
            "propeller_model_valid", "status", "7"
            "unallocated_torque", "physics", "9"
            "unallocated_thrust", "physics", "9"
            "rotor_speed_rad_s", "physics", "9"
            "rotor_thrust_n", "physics", "9"
            "rotor_torque_nm", "physics", "9"
            "rotor_angle_rad", "physics", "9"
            "rotor_acceleration_rad_s2", "physics", "9"
            "rotor_drag_frd_n", "physics", "9"
            "rotor_rolling_frd_nm", "physics", "9"
            "rotor_wrench", "physics", "9"
            "rotor_environment", "physics", "9"
            "rotor_telemetry", "physics", "9"
            "esc_status", "physics", "9"
            "power_bus", "physics", "9"
            "body_aero", "physics", "9"
            "battery_current_a", "physics", "9"
            "battery_current_total_a", "physics", "9"
            "motor_current_a", "physics", "9"
            "esc_duty", "physics", "9"
            "winding_temperature_degc", "physics", "9"
            "force_frd_n", "physics", "9"
            "torque_frd_nm", "physics", "9"
            "imbalance_force_frd_n", "physics", "9"
            "external_wrench", "physics", "9"
            "air_density_kg_m3", "physics", "9"
            "propeller_thrust_n", "physics", "9"
            "x_k", "physics", "9"
            "x_next", "physics", "9"
            "wind_ned_m_s", "physics", "9"
            "wind_white_noise", "physics", "9"
            "time_plant_s", "physics", "9"
            "time_inner_loop_s", "physics", "9"
            "mass_properties", "parameter", "9"
            ];
        cache = table(r(:, 1), r(:, 2), str2double(r(:, 3)), VariableNames=["name", "class", "group"]);
    end
    t = cache;
end
