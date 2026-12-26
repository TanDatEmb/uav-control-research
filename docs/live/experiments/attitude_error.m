function result = attitude_error(axis)
%ATTITUDE_ERROR Experiment 3 of docs/live/math_frames.m: the error (10) over the angle between two attitudes.
%   Fields: angle (rad), error (length, from the functions), theory.
    if norm(axis) == 0
        error("attitude_error:zero", "The angular velocity must not be zero.")
    end
    axis = axis / norm(axis);
    angle = linspace(0, pi, 16);
    q = attitude_from_angles(10, 20, 30);
    result = struct("angle", angle, "error", zeros(size(angle)), "theory", 2 * sin(angle / 2));
    for n = 1:numel(angle)
        wanted = frames.quatMultiply(q, frames.quatFromRotationVector(axis * angle(n)));
        turn = frames.quatCanonical(frames.quatMultiply(frames.quatConjugate(q), wanted));
        result.error(n) = norm(2 * turn(2:4));
    end
    fine = linspace(0, pi, 200);
    clf
    plot(fine, 2 * sin(fine / 2), "-", angle, result.error, "o", fine, fine, "k:", LineWidth=1.5)
    xlabel("Angle \alpha between the attitudes (rad)")
    ylabel("Length of the error (1)")
    legend("Theory (10)", "Program", "Angle itself", Location="northwest")
    grid on
end
