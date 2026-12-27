function torque_nm = rotorDragTorque(omega_rad_s, inplane_speed_m_s, rotor_drag_coeff_n_s2_m)
%ROTORDRAGTORQUE Share of the propeller torque that the work of the rotor drag covers, level bemt.
%   torque_nm = propulsion.rotorDragTorque(omega_rad_s, inplane_speed_m_s, rotor_drag_coeff_n_s2_m)
%     omega_rad_s              rad/s, >= 0
%     inplane_speed_m_s        m/s, >= 0, |v_perp| as in propulsion.bemtThrustTorque
%     rotor_drag_coeff_n_s2_m  k_H of the drag H = -k_H omega v_perp that acts on the body, >= 0
%   Drag power over omega: |H| |v_perp| / omega = k_H |v_perp|^2 = rho pi R^3 (omega R)^2 mu C_H (docs/PLANT_ARCHITECTURE.md
%   7.2 L2). propulsion.bemtCoefficients gives the total power; the motion of the vehicle supplies this part of it, not the
%   shaft. The shaft torque can become negative, near mu = 0.3 without tilt at the reference density: a result of the size
%   of k_H (several times that of a stiff blade), not evidence of windmilling. Zero below 1 rad/s, where
%   propulsion.bemtThrustTorque skips the solve.
%   Code generation compatible. The caller checks the inputs.
    torque_nm = 0;
    if omega_rad_s >= 1
        torque_nm = rotor_drag_coeff_n_s2_m * inplane_speed_m_s^2;
    end
end
