function result = propeller_ground_effect(p)
%PROPELLER_GROUND_EFFECT Experiment 3 of docs/live/math_propeller.m: thrust factor against the height of the hub in radii.
%   Fields: height (radii), factor (model), theory (equation (14)).
    height = [0.5 0.6 0.75 1 1.5 2 3 4 5 6 7 8 9];
    radius = p.propulsion.blade.radius_m;
    result = struct("height", height, "theory", 1 ./ (1 - 1 ./ (4 * height).^2), ...
        "factor", arrayfun(@(z) propulsion.groundEffectFactor(z * radius, [0; 0; 1], zeros(3, 1), radius), height));
    fine = linspace(0.5, max(height), 300);
    clf
    plot(fine, 1 ./ (1 - 1 ./ (4 * fine).^2), "-", height, result.factor, "o", LineWidth=1.5)
    xlabel("Height of the hub h_r/R (1)")
    ylabel("Thrust factor T/T_\infty (1)")
    legend("Theory (14)", "Model")
    grid on
end
