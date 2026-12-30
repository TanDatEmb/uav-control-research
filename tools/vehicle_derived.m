function out = vehicle_derived(d, v)
%VEHICLE_DERIVED Values that follow from the vehicle of the panel (issue #355).
%   out = vehicle_derived(d, v): d from tools/vehicle_description.m, v a struct with one value per name of d.defaults.
%   out fields (all computed, none typed):
%     weight_n, thrust_max_n  total weight and total thrust at full command
%     thrust_to_weight        thrust_max_n / weight_n
%     hover_thrust            share of full thrust that holds the weight, the unit of MPC_THR_HOVER
%     hover_speed_rad_s       rotor speed in hover
%     yaw_gain_factor         factor for MC_YAWRATE_K that keeps the yaw loop gain for the tilt of v (alloc.yawGainForTilt)
%     problems                string array of what makes the vehicle not valid (empty when it is)
%   Needs src on the path.
    n = numel(d.rotor);
    inertia = [v.inertia_xx_kg_m2 v.inertia_yy_kg_m2 v.inertia_zz_kg_m2];
    out.weight_n = v.mass_kg * d.g;
    out.thrust_max_n = n * v.thrust_coeff_n_s2 * d.alloc.SIM_GZ_EC_MAX^2;
    out.thrust_to_weight = out.thrust_max_n / out.weight_n;
    out.hover_thrust = 1 / out.thrust_to_weight;
    out.hover_speed_rad_s = sqrt(out.weight_n / (n * v.thrust_coeff_n_s2));
    out.problems = strings(1, 0);
    scalars = [v.mass_kg v.thrust_coeff_n_s2 v.lag_up_s v.lag_down_s v.esc_current_max_a v.battery_capacity_ah];
    if ~all(isfinite([scalars inertia v.command_delay_s])) || any(scalars <= 0) || any(inertia <= 0) || v.command_delay_s < 0
        out.problems(end + 1) = "Mass, inertia, thrust constant, lags, ESC limit and battery capacity must be positive numbers.";
    end
    if out.thrust_to_weight <= 1
        out.problems(end + 1) = "The thrust at full command does not lift the weight.";
    end
    if any(2 * inertia > sum(inertia) + 1e-12 * max(inertia))   % each moment of inertia is at most the sum of the other two
        out.problems(end + 1) = "The inertia breaks the triangle inequality (each value must be at most the sum of the other two).";
    end
    tilt = v.tilt_deg;
    out.yaw_gain_factor = NaN;
    try
        [~, declared] = propulsion.motorAxes([d.rotor.position_frd_m], [d.rotor.spin_dir], tilt);
        out.yaw_gain_factor = alloc.yawGainForTilt(alloc.withRotorAxes(d.alloc, declared));
    catch cause
        out.problems(end + 1) = string(cause.message);
    end
end
