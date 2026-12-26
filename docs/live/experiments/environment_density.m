function result = environment_density(p)
%ENVIRONMENT_DENSITY Experiment 1 of docs/live/math_environment.m: density over the height, theory and model; p from environment_data.
%   Fields: height (m above the sea), density, theory (kg/m^3, equation (3)).
    r = environment_results(p);
    height = 0:500:5000;
    result = struct("height", height, "theory", r.density(height), "density", arrayfun(@(h) env.airDensity(h, p.environment), height));
    fine = linspace(0, height(end), 200);
    tiledlayout(1, 2, TileSpacing="compact")
    nexttile
    plot(fine, r.density(fine), "-", height, result.density, "o", LineWidth=1.5)
    xlabel("Height above the sea (m)")
    ylabel("Density \rho (kg/m^3)")
    legend("Theory", "Model")
    grid on
    nexttile
    plot(fine, sqrt(r.density(0) ./ r.density(fine)), LineWidth=1.5)
    xlabel("Height above the sea (m)")
    ylabel("Rotor speed and power in hover (1)")
    grid on
end
