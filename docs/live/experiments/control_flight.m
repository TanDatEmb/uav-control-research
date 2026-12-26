function run = control_flight(c, distance, time)
%CONTROL_FLIGHT A point mass flown to the north by the position controller, for docs/live/math_control.m; c from control_data.
%   It takes the attitude and thrust setpoint at once. Fields: position (m), speed (m/s), acceleration (m/s^2).
    dt = c.dt3;
    g = c.gains;
    s = ctrl.positionControlInit(g, true);
    target = struct("timestamp", uint64(0), "position", [distance; 0; 0], "velocity", NaN(3, 1), "acceleration", NaN(3, 1), ...
        "yaw", 0, "yawspeed", NaN);
    x = [zeros(6, 1); 1; zeros(6, 1)];
    [run.position, run.speed, run.acceleration] = deal(zeros(size(time)));
    for n = 1:numel(time)
        lpos = plant.truthBuses(plant.truthTopics(x, zeros(13, 1), time(n)));
        [att, ~, ~, s] = ctrl.positionControl(lpos, target, uint8(5), Inf, false, NaN, s, g, dt);
        a = [0; 0; c.g] + frames.rotateBodyToWorld(att.q_d, att.thrust_body) * c.g / g.MPC_THR_HOVER;
        [run.position(n), run.speed(n), run.acceleration(n)] = deal(x(1), x(4), a(1));
        x(1:6) = x(1:6) + dt * [x(4:6) + dt / 2 * a; a];
    end
end
