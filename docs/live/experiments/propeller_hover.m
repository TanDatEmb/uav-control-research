function result = propeller_hover(p)
%PROPELLER_HOVER Experiment 1 of docs/live/math_propeller.m: thrust and torque in hover, square law and blade theory of the model; p from propeller_data.
%   Fields: speed, thrust, torque (model, level bemt), thrust_theory, torque_theory (equation (7)).
    speeds = linspace(0.2, 1.6, 8) * p.propeller_operating_speed_rad_s;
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
    yline(propeller_results(p).thrust, "k:", LineWidth=1.2)
    xlabel("Rotor speed \omega (rad/s)")
    ylabel("Thrust T (N)")
    legend("Square law", "Model, blade theory", "Thrust at \omega_0", Location="southoutside")
    grid on
    nexttile
    plot(fine, p.propulsion.rotor_moment_coeff_nm_s2 * fine.^2, "-", speeds, result.torque, "o", LineWidth=1.5)
    xlabel("Rotor speed \omega (rad/s)")
    ylabel("Torque Q (N m)")
    grid on
end
