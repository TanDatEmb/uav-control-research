function result = turning_attitude(q0, rate)
%TURNING_ATTITUDE Experiment 2 of docs/live/math_frames.m: constant angular velocity, equation (8) against (7) in small steps.
%   Fields: time (s), attitude (4xN, equation (7) by the midpoint rule), theory (4xN, equation (8)).
    if norm(rate) == 0
        error("turning_attitude:zero", "The angular velocity must not be zero.")
    end
    time = linspace(0, 2 * pi / norm(rate), 2001);
    dt = time(2);
    [result.attitude, result.theory] = deal(zeros(4, numel(time)));
    result.time = time;
    q = q0;
    for n = 1:numel(time)
        result.attitude(:, n) = q;
        result.theory(:, n) = frames.quatMultiply(q0, frames.quatFromRotationVector(rate * time(n)));
        middle = frames.quatNormalize(q + dt / 2 * frames.quatDerivative(q, rate));
        q = frames.quatNormalize(q + dt * frames.quatDerivative(middle, rate));
    end
    theory = frames.quatToEuler(result.theory);
    model = frames.quatToEuler(result.attitude);
    few = 1:100:numel(time);
    clf
    plot(time, theory(1, :), ".", time, theory(2, :), ".", time, theory(3, :), ".", MarkerSize=5)   % dots: the angles jump at half a turn
    hold on
    plot(time(few), model(:, few), "ko", MarkerSize=5)
    xlabel("Time (s)")
    ylabel("Angle (rad)")
    legend("Roll", "Pitch", "Yaw", "In small steps", Location="eastoutside")
    grid on
end
