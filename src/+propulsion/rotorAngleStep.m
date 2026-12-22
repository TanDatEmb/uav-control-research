function rotor_angle_rad = rotorAngleStep(rotor_angle_rad, omega_rad_s, spin_dir, dt)
%ROTORANGLESTEP One step of the angle of one rotor (issue #153, state rotor_angle_rad of propulsion.rotorStepInit).
%   rotor_angle_rad = propulsion.rotorAngleStep(rotor_angle_rad, omega_rad_s, spin_dir, dt)
%     rotor_angle_rad  rad, returned in [0, 2 pi); positive about the thrust axis, so CCW seen from above when upright
%     omega_rad_s      rad/s, >= 0, rotor speed, held over the step
%     spin_dir         +1 CCW, -1 CW seen from above (p_rotor(i).spin_dir)
%     dt               s, > 0
%   Code generation compatible. The caller checks the inputs, as for propulsion.rotorStep. Not wired in yet.
    rotor_angle_rad = mod(rotor_angle_rad + spin_dir * omega_rad_s * dt, 2 * pi);
    if rotor_angle_rad >= 2 * pi   % mod of a tiny negative angle can round up to 2 pi
        rotor_angle_rad = 0;
    end
end
