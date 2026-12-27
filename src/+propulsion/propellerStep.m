function [thrust_n, torque_nm, drag_frd_n, rolling_frd_nm, valid] = propellerStep(rotor_speed_rad_s, env, p_rotor, ...
    p_propulsion)
%PROPELLERSTEP Aerodynamics of every propeller (model block propeller_aero, ADR-0006 D76).
%   [thrust_n, torque_nm, drag_frd_n, rolling_frd_nm, valid] = propulsion.propellerStep(rotor_speed_rad_s, env, ...
%       p_rotor, p_propulsion)
%     rotor_speed_rad_s  12x1 from propulsion.motorMechanicalStep
%     env                RotorEnvironment bus; gzFull reads the air velocity and the body rates, bemt and advanceRatioTable also
%                        the density,
%                        gzHover nothing
%   thrust_n and torque_nm (12x1): magnitudes along and about the thrust axis. drag_frd_n and rolling_frd_nm (3x12,
%   FRD): in-plane force and moment of the propeller on the hub. All NaN after rotor N = numel(p_rotor). valid: 12x1
%   logical, false after rotor N.
%     gzHover  T = thrust_scale k_F omega^2, Q = torque_scale k_Q omega^2, no drag, no rolling moment
%     gzFull   T and Q as gzHover, drag = -k_H omega v_perp, rolling = -k_roll omega v_perp (gz: no spin sign);
%              v_perp = v - (v . axis_frd) axis_frd, v = air_velocity + body_rates x r_i; the scales do not act on them
%     bemt     T and torque from propulsion.bemtThrustTorque with V_c = v . axis_frd and |v_perp|, the torque
%              less propulsion.rotorDragTorque, then T and Q times the scales, drag as gzFull, rolling = propulsion.rollingMoment (with the spin sign);
%              valid false in fast descent
%     advanceRatioTable  as bemt, but T and Q from C_T(J), C_P(J) (propulsion.propellerCoefficients), no torque subtracted; valid false outside
%              the table
%   Ground effect and vortex-ring flag follow in their own steps (propulsion.groundEffectStep, propulsion.vortexRingStep).
%   Error ids: propulsion:input, propulsion:params.
    hover = p_propulsion.level.propeller == propulsion.PropellerModel.gzHover;
    bemt = ~hover && p_propulsion.level.propeller == propulsion.PropellerModel.bemt;
    byTable = ~hover && ~bemt && p_propulsion.level.propeller == propulsion.PropellerModel.advanceRatioTable;
    if ~hover && ~bemt && ~byTable && p_propulsion.level.propeller ~= propulsion.PropellerModel.gzFull
        error("propulsion:params", "This propeller level is not implemented.");
    end
    if ~hover
        checkAirInputs(env, p_rotor, p_propulsion, numel(p_rotor));
    end
    if bemt
        checkBlade(p_propulsion);
    end
    if byTable
        checkTable(p_propulsion);
    end
    if bemt || byTable
        checkDensityAndSpin(env, p_rotor, numel(p_rotor));
    end
    thrust_n = NaN(12, 1);
    torque_nm = NaN(12, 1);
    drag_frd_n = NaN(3, 12);
    rolling_frd_nm = NaN(3, 12);
    valid = false(12, 1);
    for i = 1:numel(p_rotor)
        omega = rotor_speed_rad_s(i);
        thrust_n(i) = p_rotor(i).thrust_scale * (p_propulsion.motor_thrust_coeff_n_s2 * omega^2);
        torque_nm(i) = p_rotor(i).torque_scale * (p_propulsion.rotor_moment_coeff_nm_s2 * omega^2);
        drag_frd_n(:, i) = -zeros(3, 1);      % -0: adding it leaves every bit of the thrust vector, also a -0
        rolling_frd_nm(:, i) = -zeros(3, 1);
        valid(i) = true;
        if ~hover
            axis_frd = p_rotor(i).axis_frd;
            hubVelocity = env.air_velocity_frd_m_s + cross(env.body_rates_frd_rad_s, p_rotor(i).position_frd_m);
            inPlaneVelocity = hubVelocity - (hubVelocity' * axis_frd) * axis_frd;
            drag_frd_n(:, i) = -(p_propulsion.rotor_drag_coeff_n_s2_m * omega * inPlaneVelocity);
            if bemt || byTable
                if bemt
                    inPlaneSpeed = sqrt(sum(inPlaneVelocity .^ 2));
                    [thrust, torque, valid(i)] = propulsion.bemtThrustTorque(omega, hubVelocity' * axis_frd, ...
                        inPlaneSpeed, env.air_density_kg_m3, p_propulsion.blade);
                    torque = torque - propulsion.rotorDragTorque(omega, inPlaneSpeed, p_propulsion.rotor_drag_coeff_n_s2_m);
                else
                    t = p_propulsion.advance_ratio_table;
                    ratio = propulsion.advanceRatio(hubVelocity' * axis_frd, omega, t.diameter_m);
                    [thrustCoeff, powerCoeff, valid(i)] = propulsion.propellerCoefficients(ratio, t.advance_ratio, ...
                        t.thrust_coeff, t.power_coeff);
                    [thrust, torque] = propulsion.propellerThrustTorque(thrustCoeff, powerCoeff, env.air_density_kg_m3, ...
                        omega, t.diameter_m);
                end
                thrust_n(i) = p_rotor(i).thrust_scale * thrust;
                torque_nm(i) = p_rotor(i).torque_scale * torque;
                rolling_frd_nm(:, i) = propulsion.rollingMoment(omega, inPlaneVelocity, p_rotor(i).spin_dir, ...
                    p_propulsion.rolling_moment_coeff_nm_s2_m);
            else
                rolling_frd_nm(:, i) = -(p_propulsion.rolling_moment_coeff_nm_s2_m * omega * inPlaneVelocity);
            end
        end
    end
end

function checkAirInputs(env, p_rotor, pp, n)
    % What every level above gzHover reads: the two coefficients, the air data, the hub positions, and a unit axis for the
    % in-plane projection.
    if ~isfield(pp, "rotor_drag_coeff_n_s2_m") || ~isfield(pp, "rolling_moment_coeff_nm_s2_m")
        error("propulsion:params", "Propeller levels above gzHover need rotor_drag_coeff_n_s2_m and rolling_moment_coeff_nm_s2_m.");
    end
    if ~(finiteScalar(pp.rotor_drag_coeff_n_s2_m) && pp.rotor_drag_coeff_n_s2_m >= 0 ...
            && finiteScalar(pp.rolling_moment_coeff_nm_s2_m) && pp.rolling_moment_coeff_nm_s2_m >= 0)
        error("propulsion:params", "The drag and rolling moment coefficients must be finite real double scalars >= 0.");
    end
    if ~finiteVector(env.air_velocity_frd_m_s) || ~finiteVector(env.body_rates_frd_rad_s)
        error("propulsion:input", "env.air_velocity_frd_m_s and env.body_rates_frd_rad_s must be finite real 3x1 doubles.");
    end
    for i = 1:n
        if ~finiteVector(p_rotor(i).position_frd_m) || ~finiteVector(p_rotor(i).axis_frd) ...
                || abs(sum(p_rotor(i).axis_frd .^ 2) - 1) > 1e-9
            error("propulsion:params", "p_rotor(%d): position_frd_m finite 3x1, axis_frd a unit vector.", i);
        end
    end
end

function checkBlade(pp)
    % The blade data of propulsion.bemtCalibration.
    if ~isfield(pp, "blade") || ~isstruct(pp.blade) || ~isscalar(pp.blade) ...
            || ~(isfield(pp.blade, "motor_thrust_coeff_n_s2") ...
            && isfield(pp.blade, "rotor_moment_coeff_nm_s2") ...
            && isfield(pp.blade, "reference_density_kg_m3") && isfield(pp.blade, "radius_m") ...
            && isfield(pp.blade, "solidity") && isfield(pp.blade, "lift_slope_per_rad") ...
            && isfield(pp.blade, "induced_power_factor") && isfield(pp.blade, "hover_inflow_ratio") ...
            && isfield(pp.blade, "pitch_75_rad") && isfield(pp.blade, "profile_drag_coeff"))
        error("propulsion:params", "Propeller bemt needs blade (propulsion.bemtCalibration).");
    end
    b = pp.blade;
    if ~(positiveScalar(b.motor_thrust_coeff_n_s2) && positiveScalar(b.rotor_moment_coeff_nm_s2) ...
            && positiveScalar(b.reference_density_kg_m3) && positiveScalar(b.radius_m) ...
            && positiveScalar(b.solidity) && positiveScalar(b.lift_slope_per_rad) ...
            && positiveScalar(b.induced_power_factor) && positiveScalar(b.hover_inflow_ratio) ...
            && positiveScalar(b.pitch_75_rad) && positiveScalar(b.profile_drag_coeff))
        error("propulsion:params", "The blade data must be finite positive real double scalars.");
    end
end

function checkTable(pp)
    % The table of level advanceRatioTable: columns of equal length, at least two rows, J strictly increasing.
    if ~isfield(pp, "advance_ratio_table") || ~isstruct(pp.advance_ratio_table) || ~isscalar(pp.advance_ratio_table) ...
            || ~(isfield(pp.advance_ratio_table, "advance_ratio") && isfield(pp.advance_ratio_table, "thrust_coeff") ...
            && isfield(pp.advance_ratio_table, "power_coeff") && isfield(pp.advance_ratio_table, "diameter_m"))
        error("propulsion:params", "Propeller advanceRatioTable needs advance_ratio_table with advance_ratio, " + ...
            "thrust_coeff, power_coeff and diameter_m.");
    end
    t = pp.advance_ratio_table;
    rows = size(t.advance_ratio, 1);
    if ~(rows >= 2 && finiteColumn(t.advance_ratio, rows) && finiteColumn(t.thrust_coeff, rows) ...
            && finiteColumn(t.power_coeff, rows) && all(diff(t.advance_ratio) > 0) && positiveScalar(t.diameter_m))
        error("propulsion:params", "advance_ratio_table: finite double columns of equal length, at least 2 rows, " + ...
            "advance_ratio strictly increasing, diameter_m > 0.");
    end
end

function checkDensityAndSpin(env, p_rotor, n)
    % What bemt and advanceRatioTable read besides their own data.
    for i = 1:n
        if ~finiteScalar(p_rotor(i).spin_dir) || abs(p_rotor(i).spin_dir) ~= 1
            error("propulsion:params", "p_rotor(%d): spin_dir must be +1 or -1.", i);
        end
    end
    if ~positiveScalar(env.air_density_kg_m3)
        error("propulsion:input", "env.air_density_kg_m3 must be a finite real double scalar > 0.");
    end
end

function ok = finiteVector(x)
    ok = isa(x, "double") && isreal(x) && isequal(size(x), [3 1]) && all(isfinite(x));
end

function ok = finiteColumn(x, rows)
    ok = isa(x, "double") && isreal(x) && ismatrix(x) && size(x, 1) == rows && size(x, 2) == 1 && all(isfinite(x(:)));
end

function ok = finiteScalar(x)
    ok = isa(x, "double") && isscalar(x) && isreal(x) && isfinite(x);
end

function ok = positiveScalar(x)
    ok = finiteScalar(x) && x > 0;
end
