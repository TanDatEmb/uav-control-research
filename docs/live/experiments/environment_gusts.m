function result = environment_gusts(p)
%ENVIRONMENT_GUSTS Experiment 2 of docs/live/math_environment.m: correlation of the gusts, theory and model; p from environment_data.
%   A long record per kind of gust, in steps of a twentieth of the time L / V, in hover. The seed is that of the scenario.
%   Fields: lag (V t / L), along, vertical (correlation over sigma^2), along_theory, vertical_theory (equation (6)).
    r = environment_results(p);
    wind = norm(p.environment.wind_ned_m_s(1:2));
    delta = 1 / 20;
    count = 60000;
    noise = env.windWhiteNoise(p.gust_seed, count);
    lags = 0:5:100;
    result.lag = lags * delta;
    result.along = correlation(1);
    result.vertical = correlation(3);
    result.along_theory = exp(-result.lag);
    result.vertical_theory = exp(-result.lag) .* (1 - result.lag / 2);

    x = linspace(0, result.lag(end), 200);
    clf
    plot(x, exp(-x), "-", x, exp(-x) .* (1 - x / 2), "-", LineWidth=1.5)
    hold on
    plot(result.lag, result.along, "o", result.lag, result.vertical, "s", LineWidth=1.3)
    xlabel("Distance x = V t/L (1)")
    ylabel("Correlation (1)")
    legend("Along the wind, theory", "Vertical, theory", "Along the wind, model", "Vertical, model")
    grid on

    function c = correlation(axis)
        s = env.drydenStepInit();
        dt = delta * r.length(axis) / wind;
        gust = zeros(1, count);
        for n = 1:count
            [w, s] = env.drydenStep(p.gust_height_m, wind, noise(:, n), s, p.environment, dt);
            gust(n) = w(axis) - p.environment.wind_ned_m_s(axis);
        end
        gust = gust(501:end) / r.sigma(axis);   % settled
        c = arrayfun(@(lag) mean(gust(1:end-lag) .* gust(1+lag:end)), lags);
    end
end
