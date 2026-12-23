function trim = trim_hover(cfg)
%TRIM_HOVER Rotor speeds that hold a level hover at zero velocity with the L0 rotor group (issue #103).
%   trim = trim_hover(cfg) solves the speeds of the used rotors so that the rigid-body derivative is zero. cfg is a
%   scalar struct; every field is optional and replaces the value of config/ (struct() = the X500 of config/vehicle):
%     vehicle     rigid_body_params struct: mass_kg, inertia_kg_m2, gravity_m_s2
%     rotor       p_rotor of rotor_params (1xN struct array); N rotors are used
%     propulsion  p_propulsion of rotor_params; the switch imbalance is taken as false (its force is zero on average)
%     environment environment_params (config/env): atmosphere level, altitude of the NED origin, mean wind (without turbulence)
%     body_aero_params  (config/vehicle): body drag level and drag areas. With drag a horizontal wind leaves no
%                 level hover (trim:noSolution)
%   Motor and ESC are always taken at L0 (gzLag, passThrough), whatever the levels in propulsion: a speed governor holds the
%   same hover speeds, and the governor state is not a state of linearize_hover.
%   trim fields:
%     x                      13x1 [pos_ned_m; vel_ned_m_s; q_wb; rates_rad_s]: level, at rest, 10 m above the NED origin
%                            (L0 does not depend on the height)
%     rotor_speed_rad_s      Nx1, rad/s; also the command (actuator_outputs.output) that holds it
%     residual_norm          norm of the 13x1 derivative at the trim, <= 1e-9 (SI units)
%     iterations             Newton iterations
%     p                      the vehicle, rotor, propulsion and body_aero_params structs that were used
%     environment, power     @(x) RotorEnvironment and the PowerBus (constants of config/, not read at L0)
%     rigid_body_derivative  @(x, rotor_speed_rad_s) 13x1, the function that is zero at the trim
%   Method: Newton with a central-difference Jacobian and the pseudo-inverse (minimum-norm step for N > 4), from half
%   the maximum speed. Speeds stay 0.2 % below the maximum, so that linearize_hover can step to both sides.
%   Error ids: trim:config, trim:noSolution (no level hover found: too heavy, or for example a failed rotor of four).
%   Limits: every rotor with omega_max_scale > 0 turns at 1 % or more of its own (scaled) maximum speed. With more than
%   four rotors the solver does not search all rotor-speed combinations, so trim:noSolution does not prove that none
%   exists: it can miss a hover that needs an enabled rotor stopped, or one with several rotors at their maximum speed.
    [p, environment, power] = setup(cfg);
    n = numel(p.rotor);
    x = [0; 0; -10; zeros(3, 1); 1; zeros(6, 1)];
    derivative = @(xs, omega) rigidBody(xs, omega, p, environment, power);

    omegaMax = p.propulsion.SIM_GZ_EC_MAX * [p.rotor.omega_max_scale]' / 1.002;
    omega = 0.5 * omegaMax;
    for iterations = 1:50
        J = zeros(13, n);
        for i = find(omega > 0)'   % a rotor with omega_max_scale 0 stays off
            h = zeros(n, 1);
            h(i) = 1e-3 * omega(i);
            J(:, i) = (derivative(x, omega + h) - derivative(x, omega - h)) / (2 * h(i));
        end
        next = min(max(omega - pinv(J) * derivative(x, omega), 0.01 * omegaMax), omegaMax);
        step = norm(next - omega);
        omega = next;
        if step <= 1e-12 * norm(omega)
            break
        end
    end
    residual = norm(derivative(x, omega));
    if ~(residual <= 1e-9)
        error("trim:noSolution", "No level hover found inside the rotor speed range (residual %.3g). With more than four " + ...
            "rotors this is no proof that none exists, see help trim_hover.", residual);
    end
    trim = struct("x", x, "rotor_speed_rad_s", omega, "residual_norm", residual, "iterations", iterations, "p", p, ...
        "environment", environment, "power", power, "rigid_body_derivative", derivative);
end

function dx = rigidBody(x, omega, p, environment, power)
    % A rotor step with the command equal to the speed leaves the speed unchanged, so this is the wrench at that speed.
    ref = NaN(16, 1);
    ref(1:numel(omega)) = omega;
    zeroWrench = struct("force_frd_n", zeros(3, 1), "torque_frd_nm", zeros(3, 1));
    air = environment(x);
    wrench = propulsion.rotorArrayStep(ref, propulsion.rotorArrayStepInit(p.rotor, omega), air, power, p.rotor, ...
        p.propulsion, 0.00025);
    [force, torque] = plant.wrenchSum(wrench, p.rotor, aero.bodyDrag(air, p.body_aero_params), zeroWrench);
    dx = plant.rigidBodyDerivative(x, force, torque, p.vehicle);
end

function [p, environment, power] = setup(cfg)
    if ~isstruct(cfg) || ~isscalar(cfg) || ~all(ismember(fieldnames(cfg), ["vehicle", "rotor", "propulsion", ...
            "environment", "body_aero_params"]))
        error("trim:config", "cfg must be a scalar struct with only the fields vehicle, rotor, propulsion, environment, " + ...
            "body_aero_params.");
    end
    root = fileparts(fileparts(mfilename("fullpath")));
    origPath = path;
    restorePath = onCleanup(@() path(origPath));
    for folder = ["vehicle", "env", "power"]
        addpath(fullfile(root, "config", folder));
    end
    rotor = rotor_params();
    p = struct("vehicle", rigid_body_params().rigid_body_params, "rotor", rotor.p_rotor, "propulsion", rotor.p_propulsion, ...
        "body_aero_params", body_aero_params().body_aero_params);
    air = environment_params().environment_params;
    if isfield(cfg, "environment")
        air = models.checkEnvironment(cfg.environment, air, "trim:config");
        cfg = rmfield(cfg, "environment");
    end
    for name = string(fieldnames(cfg))'
        p.(name) = cfg.(name);
    end
    if isstruct(p.propulsion) && isfield(p.propulsion, "level")
        p.propulsion.level.motor = propulsion.MotorModel.gzLag;
        p.propulsion.level.esc = propulsion.EscModel.passThrough;
    end
    if isstruct(p.propulsion) && isscalar(p.propulsion) && isfield(p.propulsion, "imbalance") ...
            && isequal(p.propulsion.imbalance, true)
        p.propulsion.imbalance = false;   % a force that turns with the rotors: zero on average, no part of a trim
    end
    maxScale = [];
    if isstruct(p.rotor) && isfield(p.rotor, "omega_max_scale")
        maxScale = [p.rotor.omega_max_scale];
    end
    if ~isstruct(p.vehicle) || ~isscalar(p.vehicle) || ~isstruct(p.propulsion) || ~isscalar(p.propulsion) ...
            || ~isfield(p.propulsion, "SIM_GZ_EC_MAX") || ~(p.propulsion.SIM_GZ_EC_MAX > 0) || isempty(maxScale) ...
            || numel(maxScale) ~= numel(p.rotor) || ~all(isfinite(maxScale) & maxScale >= 0)
        error("trim:config", "vehicle and propulsion must be scalar structs (SIM_GZ_EC_MAX > 0), rotor a struct " + ...
            "array with finite omega_max_scale >= 0.");
    end
    drag = p.body_aero_params;
    if ~isstruct(drag) || ~isscalar(drag) || ~isequal(sort(fieldnames(drag)), {'drag_area_m2'; 'level'}) ...
            || ~isstruct(drag.level) || ~isscalar(drag.level) || ~isequal(fieldnames(drag.level), {'body_aero'}) ...
            || ~isa(drag.level.body_aero, "aero.BodyAeroModel") ...
            || ~isscalar(drag.level.body_aero) || ~isa(drag.drag_area_m2, "double") || ~isequal(size(drag.drag_area_m2), [3 1]) ...
            || ~isreal(drag.drag_area_m2) || issparse(drag.drag_area_m2) || ~all(isfinite(drag.drag_area_m2) & drag.drag_area_m2 >= 0)
        error("trim:config", "body_aero_params must have the fields, types and sizes of config/vehicle, areas >= 0.");
    end
    groundZ = ground_contact_params().ground_contact_params.ground_z_ned_m;
    environment = @(x) plant.rotorEnvironment(x, air.wind_ned_m_s, plant.airDensity(x, air), groundZ);
    power = power_params().power_params;
end
