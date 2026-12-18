function entries = rigid_body_params()
%RIGID_BODY_PARAMS Placeholder generic Quad X rigid-body parameters (one dictionary entry).
%   Placeholder generic values (not a specific vehicle); SI units, FRD body frame, NED world
%   frame (ADR-0001). Motor order follows PX4 Quad X: 1 front-right, 2 rear-left, 3 front-left,
%   4 rear-right. Motor positions are derived from arm_length_m here (the plant reads motor_pos_frd_m;
%   arm_length_m is informational).
    arm = 0.25;          % m, centre to motor
    a = arm / sqrt(2);   % m, FRD x/y projection of the arm
    entries.rigid_body_params = struct( ...
        "mass_kg", 1.5, ...                                        % kg, total rigid-body mass
        "inertia_kg_m2", diag([0.015 0.015 0.025]), ...            % kg m^2, FRD inertia tensor (SPD)
        "gravity_m_s2", 9.80665, ...                               % m/s^2, gravity along NED +z
        "arm_length_m", arm, ...                                   % m, centre to motor
        "motor_pos_frd_m", a * [1 -1 1 -1; 1 -1 -1 1; 0 0 0 0], ... % m, 3x4 motor positions in FRD
        "motor_spin_dir", [1 1 -1 -1], ...                         % +1 CCW, -1 CW seen from above
        "yaw_torque_per_thrust_m", 0.016);                         % N m / N, yaw reaction ratio
end
