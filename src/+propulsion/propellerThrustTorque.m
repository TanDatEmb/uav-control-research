function [thrust_n, torque_nm] = propellerThrustTorque(thrust_coeff, power_coeff, air_density_kg_m3, omega_rad_s, diameter_m)
%PROPELLERTHRUSTTORQUE Thrust and shaft torque from the propeller coefficients C_T and C_P (issue #155).
%   [thrust_n, torque_nm] = propulsion.propellerThrustTorque(thrust_coeff, power_coeff, air_density_kg_m3, ...
%                                                            omega_rad_s, diameter_m)
%     thrust_coeff, power_coeff  from propulsion.propellerCoefficients
%     air_density_kg_m3 > 0, omega_rad_s >= 0 (rotor speed), diameter_m > 0
%   Propeller convention (UIUC and APC data), n = omega / (2 pi) in rev/s:
%     T = C_T rho n^2 D^4,  P = C_P rho n^3 D^5,  Q = P / omega = C_P rho n^2 D^5 / (2 pi)
%   k_F and k_Q of level gzHover at rho0 = 1.225 are C_T = k_F (2 pi)^2 / (rho0 D^4), C_P = k_Q (2 pi)^3 / (rho0 D^5).
%   torque_nm >= 0 for C_P >= 0: the drag torque Q of docs/PLANT_ARCHITECTURE.md 7.1, without the spin sign.
%   Code generation compatible. The caller checks the inputs, as for propulsion.rotorStep.
%   Home:
%     via | propellerStep
%     order | 80
%     eq | n = \frac{\omega}{2\pi}
%     eq | T = C_T\,\rho\,n^2 D^4
%     eq | Q = \frac{P}{\omega} = \frac{C_P\,\rho\,n^2 D^5}{2\pi}
%     text | Propeller convention of the UIUC and APC data. The coefficients $C_T$ and $C_P$ come from the advance-ratio table of the propeller (propulsion.propellerCoefficients); the table values are listed below.
%     sym | C_T | thrust coefficient table, over the advance ratio | 1 | p.propulsion.advance_ratio_table.thrust_coeff
%     sym | C_P | power coefficient table, over the advance ratio | 1 | p.propulsion.advance_ratio_table.power_coeff
%     sym | D | propeller diameter | m | p.propulsion.advance_ratio_table.diameter_m
%     sym | \rho | air density (sea-level level) | kg/m^3 | p.environment.air_density_kg_m3
%     sym | \omega | rotor speed | rad/s | -
%     try | [T, Q] = propulsion.propellerThrustTorque(p.propulsion.advance_ratio_table.thrust_coeff(1), p.propulsion.advance_ratio_table.power_coeff(1), p.environment.air_density_kg_m3, 600, p.propulsion.advance_ratio_table.diameter_m)
%   Doc: docs/project_home.m#propulsion_propellerThrustTorque
    n = omega_rad_s / (2 * pi);
    thrust_n = thrust_coeff * air_density_kg_m3 * n^2 * diameter_m^4;
    torque_nm = power_coeff * air_density_kg_m3 * n^2 * diameter_m^5 / (2 * pi);
end
