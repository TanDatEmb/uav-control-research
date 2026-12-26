function result = propeller_hover(p, speeds)
%PROPELLER_HOVER Experiment 1 of docs/live/math_propeller.m: thrust and torque in hover, square law and blade theory of the model.
%   Fields: speed, thrust, torque (model, level bemt), thrust_theory, torque_theory (equation (7)).
    result = struct("speed", speeds, "thrust", zeros(size(speeds)), "torque", zeros(size(speeds)), ...
        "thrust_theory", p.propulsion.motor_thrust_coeff_n_s2 * speeds.^2, ...
        "torque_theory", p.propulsion.rotor_moment_coeff_nm_s2 * speeds.^2);
    for n = 1:numel(speeds)
        [result.thrust(n), result.torque(n)] = rotor_in_climb(p, propulsion.PropellerModel.bemt, speeds(n), 0);
    end
    fine = linspace(0, max(speeds), 100);
    tiledlayout(1, 2, TileSpacing="compact")
    nexttile
    plot(fine, p.propulsion.motor_thrust_coeff_n_s2 * fine.^2, "-", speeds, result.thrust, "o", LineWidth=1.5)
    yline(p.mass_properties.mass_kg * p.vehicle.gravity_m_s2 / p.n_rotor, "k:", LineWidth=1.2)
    xlabel("Rotor speed \omega (rad/s)")
    ylabel("Thrust T (N)")
    legend("Square law", "Model, bemt (L2)", "Weight per rotor", Location="northwest")
    grid on
    nexttile
    plot(fine, p.propulsion.rotor_moment_coeff_nm_s2 * fine.^2, "-", speeds, result.torque, "o", LineWidth=1.5)
    xlabel("Rotor speed \omega (rad/s)")
    ylabel("Torque Q (N m)")
    grid on
end
