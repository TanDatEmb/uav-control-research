function [thrust_n, torque_nm] = propellerThrustTorque(thrust_coeff, power_coeff, air_density_kg_m3, omega_rad_s, diameter_m)
%PROPELLERTHRUSTTORQUE Thrust and shaft torque from the propeller coefficients kT and kP (issue #155).
%   [thrust_n, torque_nm] = propulsion.propellerThrustTorque(thrust_coeff, power_coeff, air_density_kg_m3, ...
%                                                            omega_rad_s, diameter_m)
%     thrust_coeff, power_coeff  from propulsion.propellerCoefficients
%     air_density_kg_m3 > 0, omega_rad_s >= 0 (rotor speed), diameter_m > 0
%   Propeller convention (UIUC and APC data), n = omega / (2 pi) in rev/s:
%     T = kT rho n^2 D^4,  P = kP rho n^3 D^5,  Q = P / omega = kP rho n^2 D^5 / (2 pi)
%   k_F and k_Q of level gzHover at rho0 = 1.225 are kT = k_F (2 pi)^2 / (rho0 D^4), kP = k_Q (2 pi)^3 / (rho0 D^5).
%   torque_nm >= 0 for kP >= 0: the drag torque Q of docs/PLANT_ARCHITECTURE.md 7.1, without the spin sign.
%   Code generation compatible. The caller checks the inputs, as for propulsion.rotorStep. Not wired in yet.
    n = omega_rad_s / (2 * pi);
    thrust_n = thrust_coeff * air_density_kg_m3 * n^2 * diameter_m^4;
    torque_nm = power_coeff * air_density_kg_m3 * n^2 * diameter_m^5 / (2 * pi);
end
