function [wind_ned_m_s, s] = windStep(x, wind_white_noise, s, p_env, ground_z_ned_m, dt)
%WINDSTEP Wind velocity at the vehicle, one step (issue #63, docs/PLANT_ARCHITECTURE.md 11.1 and 11.3).
%   [wind_ned_m_s, s] = plant.windStep(x, wind_white_noise, s, p_env, ground_z_ned_m, dt)
%     x                 13x1 plant state [pos NED m; vel NED m/s; q wxyz; rates FRD rad/s] (ADR-0001)
%     wind_white_noise  3x1 unit normal numbers of this step (env.windWhiteNoise); not read at L0
%     s                 filter states (env.drydenStepInit); held at L0
%     p_env             environment_params: level.wind (env.WindModel), wind_ned_m_s (3x1 m/s, mean velocity of the air, NED);
%                       at level dryden also wind_speed_20ft_m_s and the four gust fields
%     ground_z_ned_m    m, ground height, NED down positive
%     dt                s, step of the wind block
%   Levels: steady returns the mean wind, dryden adds the turbulence of env.drydenStep at the height ground_z_ned_m - x(3)
%   and the airspeed |x(4:6) - mean wind|, and the discrete gust of env.discreteGustStep when gust_ned_m_s is not zero (#336).
%   +plant is an allow-listed truth reader (ADR-0001 D10); +env gets plain numbers.
%   Error ids: plant:size, plant:params.
    if ~isa(x, "double") || ~isreal(x) || ~isequal(size(x), [13 1]) || ~all(isfinite(x)) ...
            || ~isa(wind_white_noise, "double") || ~isreal(wind_white_noise) || ~isequal(size(wind_white_noise), [3 1])
        error("plant:size", "x must be a finite real 13x1 double and wind_white_noise a real 3x1 double.");
    end
    % class() and not isa(): isa of an enum class stops the grt build of the model in R2025b (#183).
    if ~strcmp(class(p_env.level.wind), "env.WindModel") || ~isscalar(p_env.level.wind) || ~isa(p_env.wind_ned_m_s, "double") ...
            || ~isreal(p_env.wind_ned_m_s) || ~isequal(size(p_env.wind_ned_m_s), [3 1]) || ~all(isfinite(p_env.wind_ned_m_s))
        error("plant:params", "p_env needs level.wind (env.WindModel) and a finite 3x1 wind_ned_m_s.");
    end
    wind_ned_m_s = p_env.wind_ned_m_s;
    if p_env.level.wind == env.WindModel.dryden
        if ~all(isfinite(wind_white_noise))
            error("plant:size", "wind_white_noise must be finite.");
        end
        if ~isa(ground_z_ned_m, "double") || ~isreal(ground_z_ned_m) || ~isscalar(ground_z_ned_m) || ~isfinite(ground_z_ned_m) ...
                || ~isa(dt, "double") || ~isreal(dt) || ~isscalar(dt) || ~isfinite(dt) || ~(dt > 0)
            error("plant:params", "ground_z_ned_m and dt must be finite real double scalars, dt > 0.");
        end
        if ~nonnegative(p_env.wind_speed_20ft_m_s) && ~(isa(p_env.wind_speed_20ft_m_s, "double") ...
                && isscalar(p_env.wind_speed_20ft_m_s) && isnan(p_env.wind_speed_20ft_m_s))
            error("plant:params", "wind_speed_20ft_m_s must be a finite real double scalar >= 0, or NaN.");
        end
        if ~isa(p_env.gust_ned_m_s, "double") || ~isreal(p_env.gust_ned_m_s) || ~isequal(size(p_env.gust_ned_m_s), [3 1]) ...
                || ~all(isfinite(p_env.gust_ned_m_s)) || ~nonnegative(p_env.gust_length_m) || ~(p_env.gust_length_m > 0) ...
                || ~(nonnegative(p_env.gust_hold_m) || isequal(p_env.gust_hold_m, Inf)) || ~nonnegative(p_env.gust_start_s)
            error("plant:params", "The gust needs a finite 3x1 gust_ned_m_s, gust_length_m > 0, gust_hold_m and gust_start_s >= 0.");
        end
        airVelocity = x(4:6) - p_env.wind_ned_m_s;
        airspeed = sqrt(sum(airVelocity .^ 2));
        [wind_ned_m_s, s] = env.drydenStep(ground_z_ned_m - x(3), airspeed, wind_white_noise, s, p_env, dt);
        if any(p_env.gust_ned_m_s ~= 0)
            [gust, s] = env.discreteGustStep(airspeed, s, p_env, dt);
            wind_ned_m_s = wind_ned_m_s + gust;
        end
    elseif p_env.level.wind ~= env.WindModel.steady
        error("plant:params", "This wind level is not implemented.");
    end
end

function yes = nonnegative(value)
    yes = isa(value, "double") && isreal(value) && isscalar(value) && isfinite(value) && value >= 0;
end
