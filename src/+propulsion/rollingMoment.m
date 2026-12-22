function moment_frd_nm = rollingMoment(omega_rad_s, inplane_velocity_frd_m_s, spin_dir, rolling_moment_coeff_nm_s2_m)
%ROLLINGMOMENT Rolling moment of one rotor in forward flight, with the spin sign (issue #60, ADR-0005 D36).
%   moment_frd_nm = propulsion.rollingMoment(omega_rad_s, inplane_velocity_frd_m_s, spin_dir, rolling_moment_coeff_nm_s2_m)
%     inplane_velocity_frd_m_s  3x1 m/s, v_perp, hub air velocity in the rotor plane, FRD
%     spin_dir                  +1 CCW, -1 CW seen from above
%   M = -s mu_1 omega v_perp: the advancing blade lifts more, so a CCW rotor flying forward rolls left. Level gzFull leaves
%   s out, as gz does; there the moments of the four rotors add up instead of cancelling.
%   Code generation compatible. The caller checks the inputs. Not wired in yet.
    moment_frd_nm = -spin_dir * rolling_moment_coeff_nm_s2_m * omega_rad_s * inplane_velocity_frd_m_s;
end
