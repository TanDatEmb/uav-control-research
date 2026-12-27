function propeller_model_valid = vortexRingStep(rotor_speed_rad_s, env, propeller_level_valid, p_rotor, p_propulsion)
%VORTEXRINGSTEP Validity flag of every rotor with the vortex-ring range (model block vortex_ring, issue #154).
%   propeller_model_valid = propulsion.vortexRingStep(rotor_speed_rad_s, env, propeller_level_valid, p_rotor, p_propulsion)
%     rotor_speed_rad_s      12x1 from propulsion.motorMechanicalStep
%     env                    RotorEnvironment bus; density, air velocity and body rates are read when the switch is on
%     propeller_level_valid  12x1 logical from propulsion.propellerStep, false after rotor N = numel(p_rotor)
%   p_propulsion.vortex_ring false: the input, unchanged. True: also false where propulsion.inVortexRing holds, with v_h
%   of the hover thrust k_F omega^2 rho / rho_0 at the present speed (nominal k_F, without thrust_scale). It only clears the flag; below 1 rad/s it leaves it.
%   A flag only: thrust and torque do not change (docs/PLANT_ARCHITECTURE.md 7.2, L3).
%   Error ids: propulsion:input, propulsion:params.
    propeller_model_valid = propeller_level_valid;
    if ~p_propulsion.vortex_ring
        return
    end
    checkRotorSlots(rotor_speed_rad_s, numel(p_rotor));
    checkInputs(env, p_rotor, p_propulsion);
    densityRatio = env.air_density_kg_m3 / p_propulsion.blade.reference_density_kg_m3;
    for i = 1:numel(p_rotor)
        omega = rotor_speed_rad_s(i);
        if omega >= 1
            hubVelocity = env.air_velocity_frd_m_s + cross(env.body_rates_frd_rad_s, p_rotor(i).position_frd_m);
            hoverThrust = p_propulsion.motor_thrust_coeff_n_s2 * omega^2 * densityRatio;
            inducedVelocity = propulsion.hoverInducedVelocity(hoverThrust, env.air_density_kg_m3, p_propulsion.blade.radius_m);
            propeller_model_valid(i) = propeller_level_valid(i) ...
                && ~propulsion.inVortexRing(hubVelocity' * p_rotor(i).axis_frd, inducedVelocity);
        end
    end
end

function checkInputs(env, p_rotor, pp)
    if ~isfield(pp, "blade") || ~isstruct(pp.blade) || ~isscalar(pp.blade) || ~isfield(pp.blade, "radius_m") ...
            || ~isfield(pp.blade, "reference_density_kg_m3") || ~positiveScalar(pp.blade.radius_m) ...
            || ~positiveScalar(pp.blade.reference_density_kg_m3)
        error("propulsion:params", "vortex_ring needs blade.radius_m and blade.reference_density_kg_m3 > 0.");
    end
    for i = 1:numel(p_rotor)
        if ~finiteVector(p_rotor(i).position_frd_m)
            error("propulsion:params", "p_rotor(%d): position_frd_m must be finite 3x1.", i);
        end
    end
    if ~positiveScalar(env.air_density_kg_m3) || ~finiteVector(env.air_velocity_frd_m_s) || ~finiteVector(env.body_rates_frd_rad_s)
        error("propulsion:input", "vortex_ring needs a finite density > 0, air velocity and body rates (3x1).");
    end
end

function ok = finiteVector(x)
    ok = isa(x, "double") && isreal(x) && isequal(size(x), [3 1]) && all(isfinite(x));
end

function ok = positiveScalar(x)
    ok = isa(x, "double") && isscalar(x) && isreal(x) && isfinite(x) && x > 0;
end
