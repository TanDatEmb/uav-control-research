function [thrust_n, torque_nm, model_valid] = bemtThrustTorque(omega_rad_s, axial_velocity_m_s, inplane_speed_m_s, air_density_kg_m3, blade)
%BEMTTHRUSTTORQUE Thrust and drag torque of one propeller, blade element momentum theory (issue #60, ADR-0005 D36).
%   [thrust_n, torque_nm, model_valid] = propulsion.bemtThrustTorque(omega_rad_s, axial_velocity_m_s, ...
%                                                                    inplane_speed_m_s, air_density_kg_m3, blade)
%     omega_rad_s         rad/s, >= 0
%     axial_velocity_m_s  m/s, hub air velocity along the thrust axis, > 0 = climb (V_c, docs/PLANT_ARCHITECTURE.md 7.1)
%     inplane_speed_m_s   m/s, >= 0, size of the hub air velocity in the rotor plane (|v_perp|)
%     air_density_kg_m3   > 0;  blade  from propulsion.bemtCalibration
%   T = rho pi R^2 (omega R)^2 C_T,  Q = rho pi R^3 (omega R)^2 C_Q; k_F omega^2 and k_Q omega^2 in hover at the reference
%   density. Q has no spin sign and can become negative in a windmilling rotor.
%   Descent: below V_c = -0.5 v_h (v_h = lambda_h omega R, local) the climb ratio is held there and model_valid is false.
%   Below 1 rad/s the solve is skipped: hover coefficients scaled with the density, model_valid true. Meant for mu <= 0.3.
%   This Q is the total power over omega, with the drag term |H| |v_perp| / omega; the caller subtracts that part
%   (propulsion.rotorDragTorque) and gets the shaft torque. H is that of gzFull; the
%   rolling moment is propulsion.rollingMoment.
%   Code generation compatible. The caller checks the inputs, as for propulsion.rotorStep.
    if omega_rad_s < 1
        densityRatio = air_density_kg_m3 / blade.reference_density_kg_m3;
        thrust_n = densityRatio * blade.motor_thrust_coeff_n_s2 * omega_rad_s^2;
        torque_nm = densityRatio * blade.rotor_moment_coeff_nm_s2 * omega_rad_s^2;
        model_valid = true;
    else
        tipSpeed = omega_rad_s * blade.radius_m;
        mu = inplane_speed_m_s / tipSpeed;
        climbRatio = axial_velocity_m_s / tipSpeed;
        lowestRatio = -0.5 * blade.hover_inflow_ratio;
        inRange = climbRatio >= lowestRatio;
        if ~inRange
            climbRatio = lowestRatio;
        end
        [inflowRatio, converged] = propulsion.bemtInflow(mu, climbRatio, blade);
        [thrustCoeff, torqueCoeff] = propulsion.bemtCoefficients(mu, climbRatio, inflowRatio, blade);
        pressureArea = air_density_kg_m3 * pi * blade.radius_m^2 * tipSpeed^2;   % N
        thrust_n = pressureArea * thrustCoeff;
        torque_nm = pressureArea * blade.radius_m * torqueCoeff;
        model_valid = inRange && converged;
    end
end
