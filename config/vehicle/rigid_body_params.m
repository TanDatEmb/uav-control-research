function entries = rigid_body_params(overrides)
%RIGID_BODY_PARAMS X500 quadrotor rigid-body, motor and thrust parameters (one dictionary entry).
%   SI units, FRD body frame with the origin at the base_link origin, NED world frame (ADR-0001).
%   Source: PX4 Gazebo x500 model, PX4/PX4-gazebo-models at bb0b9cf9 (the submodule pinned at PX4 v1.18.0),
%   models/x500_base/model.sdf (git blob bdeb665c) and models/x500/model.sdf (blob 2dd80a13, motor plugin
%   constants); BSD-3-Clause. Motor order and positions: PX4-Autopilot v1.18.0 ROMFS airframe 4001_gz_x500
%   (CA_ROTOR0..3_PX/PY/KM), which is ADR-0002 D18: 1 front-right, 2 rear-left, 3 front-left, 4 rear-right; spin
%   +1, +1, -1, -1 (turningDirection ccw, ccw, cw, cw in the SDF).
%   rigid_body_params(overrides) (issue #355, optional fields, error id rigid_body_params:override): arm_length_m, distance of the
%   hubs from the centre in the xy plane, scales x and y of all hubs (the height stays); motor_thrust_coeff_n_s2 replaces k_F and
%   with it the largest thrust. Mass and inertia do not follow: they are values of their own in the vehicle panel.
%   Parameters only, nothing copied from the files. Mass and inertia include the four rotors; the shift of the
%   centre of mass by the rotors (1.9 mm along z) is neglected: it changes Ixx by 7e-6 kg m^2 (3e-4 relative).
    if nargin < 1, overrides = struct(); end
    % base_link and the four identical rotor links (SDF inertial blocks)
    baseMass = 2.0;                                                % kg, base_link
    rotorMass = 0.016076923076923075;                              % kg, each rotor link
    baseInertia = [0.02166666666666667 0.02166666666666667 0.04000000000000001];   % kg m^2, Ixx Iyy Izz
    rotorInertia = [3.8464910483993325e-07 2.6115851691700804e-05 2.649858234714004e-05];   % kg m^2, about the rotor centre
    armXy = 0.174;                                                 % m, |x| = |y| of every rotor (SDF)
    rotorUp = 0.06;                                                % m, rotor above the base_link origin (SDF)
    % Parallel-axis terms, four rotors at (+-armXy, +-armXy, rotorUp)
    steiner = rotorMass * [armXy^2 + rotorUp^2, armXy^2 + rotorUp^2, 2 * armXy^2];
    % A spinning propeller has no fixed blade direction: use the mean of the two transverse rotor inertias for Ixx and
    % Iyy (the SDF value for one blade angle would add a spurious 1e-4 kg m^2 roll/pitch asymmetry).
    rotorTransverse = mean(rotorInertia(1:2));
    inertia = baseInertia + 4 * ([rotorTransverse rotorTransverse rotorInertia(3)] + steiner);
    % Gazebo motor plugin (models/x500/model.sdf) and PX4 simulation output range (4001_gz_x500)
    thrustCoeff = 8.54858e-06;                                     % N s^2 / rad^2, motorConstant
    speedMax = 1000;                                               % rad/s, maxRotVelocity and SIM_GZ_EC_MAX
    entries.rigid_body_params = struct( ...
        "mass_kg", baseMass + 4 * rotorMass, ...                   % kg, total rigid-body mass
        "inertia_kg_m2", diag(inertia), ...                        % kg m^2, FRD inertia tensor (SPD)
        "gravity_m_s2", 9.80665, ...                               % m/s^2, gravity along NED +z
        "motor_pos_frd_m", [armXy * [1 -1 1 -1; 1 -1 -1 1]; -rotorUp * ones(1, 4)], ... % m, 3x4 motor positions in FRD
        "motor_spin_dir", [1 1 -1 -1], ...                         % +1 CCW, -1 CW seen from above
        "yaw_torque_per_thrust_m", 0.016, ...                      % N m / N, momentConstant
        "motor_thrust_coeff_n_s2", thrustCoeff, ...                % N s^2 / rad^2, thrust = coefficient * speed^2
        "motor_speed_min_rad_s", 150, ...                          % rad/s, speed at command 0 (SIM_GZ_EC_MIN)
        "motor_speed_max_rad_s", speedMax, ...                     % rad/s, speed at command 1
        "motor_thrust_max_n", thrustCoeff * speedMax^2);           % N per motor at command 1
    for name = string(fieldnames(overrides))'
        value = overrides.(name);
        if ~isa(value, "double") || ~isreal(value) || ~isscalar(value) || ~isfinite(value) || value <= 0
            error("rigid_body_params:override", "%s must be a positive finite number.", name);
        end
        switch name
            case "arm_length_m"
                hubs = entries.rigid_body_params.motor_pos_frd_m;
                hubs(1:2, :) = hubs(1:2, :) * (value / hypot(hubs(1, 1), hubs(2, 1)));   % factor exactly 1 for the default
                entries.rigid_body_params.motor_pos_frd_m = hubs;
            case "motor_thrust_coeff_n_s2"
                entries.rigid_body_params.motor_thrust_coeff_n_s2 = value;
                entries.rigid_body_params.motor_thrust_max_n = value * speedMax^2;
            otherwise
                error("rigid_body_params:override", "%s cannot be overridden.", name);
        end
    end
end
