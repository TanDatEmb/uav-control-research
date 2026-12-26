function [thrust, torque] = rotor_in_climb(p, level, speed, climb)
%ROTOR_IN_CLIMB Thrust (N) and torque (N m) of one rotor of the model at the reference density, for the experiments of docs/live.
%   [thrust, torque] = rotor_in_climb(p, level, speed, climb): propeller level (propulsion.PropellerModel), rotor speed (rad/s) and
%   climb speed (m/s), in still air.
    parameters = p.propulsion;
    parameters.level.propeller = level;
    state = [zeros(5, 1); -climb; 1; zeros(6, 1)];
    air = plant.rotorEnvironment(state, zeros(3, 1), parameters.blade.reference_density_kg_m3, 0);
    [T, Q] = propulsion.propellerStep([speed * ones(p.n_rotor, 1); NaN(12 - p.n_rotor, 1)], air, p.rotor, parameters);
    thrust = T(1);
    torque = Q(1);
end
