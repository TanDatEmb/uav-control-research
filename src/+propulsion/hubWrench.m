function rotor_wrench = hubWrench(thrust_n, torque_nm, drag_frd_n, rolling_frd_nm, imbalance_frd_n, ...
    rotor_speed_rad_s, rotor_speed_prev_rad_s, env, p_rotor, p_propulsion, dt)
%HUBWRENCH Force and moment of every rotor on the body at its hub (model block hub_wrench, ADR-0006 D76).
%   rotor_wrench = propulsion.hubWrench(thrust_n, torque_nm, drag_frd_n, rolling_frd_nm, imbalance_frd_n, ...
%       rotor_speed_rad_s, rotor_speed_prev_rad_s, env, p_rotor, p_propulsion, dt)
%     thrust_n, torque_nm, drag_frd_n, rolling_frd_nm  outputs of propulsion.propellerStep (thrust after propulsion.groundEffectStep)
%     imbalance_frd_n                                  3x12, output of propulsion.imbalanceStep
%     rotor_speed_rad_s, rotor_speed_prev_rad_s        12x1, speeds after and before this step (momentum only)
%     env                                              RotorEnvironment bus (momentum: body_rates_frd_rad_s)
%     dt                                               s, > 0 (momentum only)
%   rotor_wrench: RotorWrench bus (3x12 FRD; column i acts at hub i, NaN after rotor N = numel(p_rotor)).
%     reactionOnly  F = T a + drag + imbalance, M = -s_i Q a + rolling, a = axis_frd (a = [0; 0; -1] gives M = [0; 0; s_i Q])
%     momentum      M also -s_i J_r (domega/dt a + omega (body_rates x a)), domega/dt = (omega - omega_prev) / dt: minus the
%                   rate of change of the rotor momentum s_i J_r omega a (docs/PLANT_ARCHITECTURE.md 7.5)
%   J_r = p_propulsion.motor.rotor_inertia_kg_m2. Error ids: propulsion:params, propulsion:input.
    momentum = p_propulsion.level.rotor_body == propulsion.RotorBodyModel.momentum;
    if ~momentum && p_propulsion.level.rotor_body ~= propulsion.RotorBodyModel.reactionOnly
        error("propulsion:params", "This rotor_body level is not implemented (ADR-0005 D38).");
    end
    if momentum
        checkMomentumInputs(rotor_speed_rad_s, rotor_speed_prev_rad_s, env, numel(p_rotor), p_propulsion, dt);
    end
    rotor_wrench = struct("force_frd_n", NaN(3, 12), "moment_frd_nm", NaN(3, 12));
    for i = 1:numel(p_rotor)
        axis_frd = p_rotor(i).axis_frd;
        rotor_wrench.force_frd_n(:, i) = thrust_n(i) * axis_frd + drag_frd_n(:, i) + imbalance_frd_n(:, i);
        moment = -p_rotor(i).spin_dir * torque_nm(i) * axis_frd + rolling_frd_nm(:, i);
        if momentum
            acceleration = (rotor_speed_rad_s(i) - rotor_speed_prev_rad_s(i)) / dt;
            moment = moment - p_rotor(i).spin_dir * p_propulsion.motor.rotor_inertia_kg_m2 ...
                * (acceleration * axis_frd + rotor_speed_rad_s(i) * cross(env.body_rates_frd_rad_s, axis_frd));
        end
        rotor_wrench.moment_frd_nm(:, i) = moment;
    end
end

function checkMomentumInputs(speed, previous, env, n, pp, dt)
    if ~isfield(pp, "motor") || ~isstruct(pp.motor) || ~isscalar(pp.motor) || ~isfield(pp.motor, "rotor_inertia_kg_m2")
        error("propulsion:params", "rotor_body momentum needs motor.rotor_inertia_kg_m2 (config/vehicle/rotor_params.m).");
    end
    inertia = pp.motor.rotor_inertia_kg_m2;
    if ~isa(inertia, "double") || ~isscalar(inertia) || ~isreal(inertia) || ~isfinite(inertia) || inertia <= 0
        error("propulsion:params", "motor.rotor_inertia_kg_m2 must be a finite real double scalar > 0.");
    end
    checkRotorSlots(speed, n);
    checkRotorSlots(previous, n);
    if ~isa(dt, "double") || ~isscalar(dt) || ~isreal(dt) || ~isfinite(dt) || dt <= 0
        error("propulsion:input", "dt must be a finite positive double scalar.");
    end
    rates = env.body_rates_frd_rad_s;
    if ~isa(rates, "double") || ~isreal(rates) || ~isequal(size(rates), [3 1]) || ~all(isfinite(rates))
        error("propulsion:input", "env.body_rates_frd_rad_s must be a finite real 3x1 double.");
    end
end
