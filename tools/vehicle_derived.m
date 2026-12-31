function out = vehicle_derived(d, v)
%VEHICLE_DERIVED Values that follow from the vehicle of the panel (issue #355).
%   out = vehicle_derived(d, v): d from tools/vehicle_description.m, v a struct with one value per name of d.defaults.
%   out fields (all computed, none typed):
%     weight_n, thrust_max_n  total weight and total thrust at full command
%     thrust_to_weight        thrust_max_n / weight_n
%     hover_thrust            share of full thrust that holds the weight, the unit of MPC_THR_HOVER
%     hover_speed_rad_s       rotor speed in hover
%     yaw_gain_factor         factor for MC_YAWRATE_K that keeps the yaw loop gain for the tilt of v (alloc.yawGainForTilt)
%     loop_gain_factor        1x4, roll, pitch, yaw, vertical: acceleration per normalised command over that of the default vehicle
%     notes                   string array: what the controller does not follow by itself (loop gains, hover thrust), for the user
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
    scalars = [v.mass_kg v.arm_length_m v.thrust_coeff_n_s2 v.lag_up_s v.lag_down_s v.esc_current_max_a v.battery_capacity_ah];
    if ~all(isfinite([scalars inertia v.command_delay_s])) || any(scalars <= 0) || any(inertia <= 0) || v.command_delay_s < 0
        out.problems(end + 1) = "Mass, inertia, arm length, thrust constant, lags, ESC limit and battery capacity must be positive numbers.";
    end
    if out.thrust_to_weight <= 1
        out.problems(end + 1) = "The thrust at full command does not lift the weight.";
    end
    if any(2 * inertia > sum(inertia) + 1e-12 * max(inertia))   % each moment of inertia is at most the sum of the other two
        out.problems(end + 1) = "The inertia breaks the triangle inequality (each value must be at most the sum of the other two).";
    end
    tilt = v.tilt_deg;
    out.yaw_gain_factor = NaN;
    out.loop_gain_factor = nan(1, 4);
    out.notes = strings(1, 0);
    if any([scalars inertia] <= 0) || ~all(isfinite([scalars inertia])), return, end   % nothing to compute with
    try
        body = struct("arm_length_m", v.arm_length_m, "motor_thrust_coeff_n_s2", v.thrust_coeff_n_s2);
        rotor = rotor_params("motor_params", body).p_rotor;   % refuses a thrust constant that the blade model cannot have
        mixer = d.alloc;
        geometry = x500_corrected(body).x500_corrected;
        for name = string(fieldnames(geometry))'
            if startsWith(name, "CA_"), mixer.(name) = geometry.(name); end
        end
        [~, declared] = propulsion.motorAxes([rotor.position_frd_m], [rotor.spin_dir], tilt);
        mixer = alloc.withRotorAxes(mixer, declared);
        out.yaw_gain_factor = alloc.yawGainForTilt(mixer);
        out.loop_gain_factor = accelerationPerCommand(mixer, v) ./ accelerationPerCommand(d.alloc, d.defaults);
    catch cause
        out.problems(end + 1) = string(cause.message);
        return
    end
    if any(abs(out.loop_gain_factor - 1) > 0.01)
        out.notes(end + 1) = sprintf("With the same gains the loops are x %.2f (roll), x %.2f (pitch), x %.2f (yaw), x %.2f (vertical) " + ...
            "of the default vehicle: check the gains.", ...
            out.loop_gain_factor);
    end
    if abs(out.hover_thrust - d.controller_hover_thrust) > 0.01
        out.notes(end + 1) = sprintf("This vehicle hovers at %.2f of full thrust, the controller expects %.2f unless you update it.", ...
            out.hover_thrust, d.controller_hover_thrust);
    end
end

function a = accelerationPerCommand(mixer, v)
    % The allocator gives B u = command ./ scale in units of CT, which is the same for every vehicle; the real thrust is k_F over CT
    % times that. Divided by the inertia and the mass: roll, pitch, yaw, vertical, up to a common factor.
    [~, scale] = alloc.mixMatrix(alloc.effectivenessMatrix(mixer));
    a = v.thrust_coeff_n_s2 ./ (scale([1 2 3 6])' .* [v.inertia_xx_kg_m2 v.inertia_yy_kg_m2 v.inertia_zz_kg_m2 v.mass_kg]);
end
