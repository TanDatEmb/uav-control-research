function checkRotorParameters(p_rotor, pp)
%CHECKROTORPARAMETERS Parameters that every level of the rotor group reads (called by propulsion.escStep, the first stage).
%   Error id: propulsion:params.
    n = numel(p_rotor);
    if ~isstruct(p_rotor) || n < 1 || n > 12
        error("propulsion:params", "p_rotor must be a struct array of 1 to 12 rotors.");
    end
    if ~isstruct(pp) || ~isscalar(pp) || ~isfield(pp, "level") || ~isfield(pp, "time_constant_up_s") ...
            || ~isfield(pp, "time_constant_down_s") || ~isfield(pp, "SIM_GZ_EC_MAX") ...
            || ~isfield(pp, "motor_thrust_coeff_n_s2") || ~isfield(pp, "rotor_moment_coeff_nm_s2")
        error("propulsion:params", "p_propulsion needs level, time_constant_up_s, time_constant_down_s, SIM_GZ_EC_MAX, " + ...
            "motor_thrust_coeff_n_s2, rotor_moment_coeff_nm_s2 (config/vehicle/rotor_params.m).");
    end
    % class() and not isa(): isa of an enum class stops the grt build of the model in R2025b (#183).
    if ~strcmp(class(pp.level.propeller), "propulsion.PropellerModel") || ~isscalar(pp.level.propeller)
        error("propulsion:params", "p_propulsion.level.propeller must be a propulsion.PropellerModel member.");
    end
    if ~isfield(pp, "ground_effect") || ~isfield(pp, "vortex_ring") || ~isfield(pp, "imbalance") ...
            || ~isfield(pp, "winding_inductance") || ~isfield(pp, "winding_temperature") ...
            || ~logicalScalar(pp.ground_effect) || ~logicalScalar(pp.vortex_ring) || ~logicalScalar(pp.imbalance) ...
            || ~logicalScalar(pp.winding_inductance) || ~logicalScalar(pp.winding_temperature)
        error("propulsion:params", "p_propulsion needs the logical scalar switches of ADR-0005 D38.");
    end
    if ~(finiteScalar(pp.time_constant_up_s) && pp.time_constant_up_s > 0 && finiteScalar(pp.time_constant_down_s) ...
            && pp.time_constant_down_s > 0 && finiteScalar(pp.SIM_GZ_EC_MAX) && pp.SIM_GZ_EC_MAX > 0 ...
            && finiteScalar(pp.motor_thrust_coeff_n_s2) && pp.motor_thrust_coeff_n_s2 > 0 ...
            && finiteScalar(pp.rotor_moment_coeff_nm_s2) && pp.rotor_moment_coeff_nm_s2 > 0)
        error("propulsion:params", "The p_propulsion constants must be finite positive real double scalars.");
    end
    for i = 1:n
        pr = p_rotor(i);
        % time_constant_scale > 0; the other scales >= 0 (0 models a failed rotor)
        if ~(finiteScalar(pr.time_constant_scale) && pr.time_constant_scale > 0 && finiteScalar(pr.thrust_scale) ...
                && pr.thrust_scale >= 0 && finiteScalar(pr.torque_scale) && pr.torque_scale >= 0 ...
                && finiteScalar(pr.omega_max_scale) && pr.omega_max_scale >= 0 && finiteScalar(pr.spin_dir) ...
                && abs(pr.spin_dir) == 1 && isa(pr.axis_frd, "double") && isequal(size(pr.axis_frd), [3 1]) ...
                && all(isfinite(pr.axis_frd)))
            error("propulsion:params", "p_rotor(%d): scales finite (time_constant_scale > 0, others >= 0), " + ...
                "spin_dir +-1, axis_frd finite 3x1.", i);
        end
    end
end

function ok = logicalScalar(x)
    ok = islogical(x) && isscalar(x);
end

function ok = finiteScalar(x)
    ok = isa(x, "double") && isscalar(x) && isreal(x) && isfinite(x);
end
