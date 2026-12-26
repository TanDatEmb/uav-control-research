function [traj_sp, s] = gotoStep(lpos, goal, yaw, s, p, dt)
%GOTOSTEP Jerk-limited way to a position and a heading (PX4 v1.18.0 mc_pos_control/GotoControl, goto_setpoint).
%   [traj_sp, s] = ctrl.gotoStep(lpos, goal, yaw, s, p, dt); one call is one GotoControl::update (20 ms).
%     lpos     VehicleLocalPosition: with s.active false the way starts at its position, velocity, acceleration and heading
%              (heading rate 0); later its x and y slow the way down when the vehicle falls behind
%     goal     3x1 m NED, finite
%     yaw      rad, heading goal, finite; the way takes the shorter turn
%     s        state from ctrl.gotoStepInit, returned updated; set s.active to false to start again at the vehicle
%     p        PX4 parameters: MPC_XY_CRUISE, MPC_XY_VEL_MAX, MPC_Z_V_AUTO_UP, MPC_Z_V_AUTO_DN (m/s), MPC_ACC_HOR,
%              MPC_ACC_UP_MAX, MPC_ACC_DOWN_MAX (m/s^2), MPC_JERK_AUTO (m/s^3), MPC_XY_ERR_MAX (m, 0 = never slow down),
%              MPC_YAWRAUTO_MAX (deg/s), MPC_YAWRAUTO_ACC (deg/s^2)
%     dt       s, clamped to [0.002, 0.04]
%   traj_sp    TrajectorySetpoint with position, velocity, acceleration, yaw and yawspeed set
%   Mirrors GotoControl::update, PositionSmoothing (single waypoint), VelocitySmoothing and HeadingSmoothing without the
%   optional speed limits of the message. The acceleration at the start is the one of lpos; PX4 takes its own filtered
%   velocity derivative.
%   Difference from PX4: v1.18.0 hands MPC_YAWRAUTO_MAX and MPC_YAWRAUTO_ACC in degrees to a smoother that works in
%   radians, so its heading is hardly limited; here they are converted.
%   Error ids: ctrl:input, ctrl:params.
    if ~isa(goal, "double") || ~isequal(size(goal), [3 1]) || ~all(isfinite(goal)) || ~isa(yaw, "double") ...
            || ~isscalar(yaw) || ~isfinite(yaw)
        error("ctrl:input", "goal must be a finite 3x1 double and yaw a finite double.");
    end
    dt = pxConstrain(dt, 0.002, 0.04);
    jerk = positive(p, "MPC_JERK_AUTO");
    accXy = positive(p, "MPC_ACC_HOR");
    vehicle = [lpos.x; lpos.y; lpos.z];
    if ~s.active
        s = ctrl.gotoStepInit();   % PX4 keeps the old durations for one step after a reset; here every way starts the same
        s.position.x = vehicle;
        s.position.v = [lpos.vx; lpos.vy; lpos.vz];
        s.position.a = [lpos.ax; lpos.ay; lpos.az];
        s.position.x0 = s.position.x;
        s.position.v0 = s.position.v;
        s.position.a0 = s.position.a;
        s.heading.v = wrap(lpos.heading);
        s.heading.a = 0;
        s.heading.v0 = s.heading.v;
        s.heading.a0 = 0;
        s.active = true;
    end

    % velocity towards the goal that still allows a stop there
    way = goal - s.position.x;
    maxZ = positive(p, "MPC_Z_V_AUTO_DN");
    accZ = positive(p, "MPC_ACC_DOWN_MAX");
    if way(3) < 0
        maxZ = positive(p, "MPC_Z_V_AUTO_UP");
        accZ = positive(p, "MPC_ACC_UP_MAX");
    end
    distance = vecNorm(way(1:2));
    velSp = zeros(3, 1);
    if distance > double(eps("single"))
        velSp(1:2) = way(1:2) / distance * min(positive(p, "MPC_XY_CRUISE"), stoppingSpeed(jerk, accXy, distance));
    end
    velSp(3) = sign(way(3)) * min(maxZ, stoppingSpeed(jerk, accZ, abs(way(3))));

    % the way waits for a vehicle that is behind it horizontally
    stretch = ones(3, 1);
    ahead = s.position.x(1:2) - vehicle(1:2);
    errorMax = pxParam(p, "MPC_XY_ERR_MAX");
    if errorMax > double(eps("single")) && dot(ahead, s.position.v(1:2)) >= 0
        stretch(1:2) = 1 - min(vecNorm(ahead) / errorMax, 1);
    end
    s.position = jerkTrajectoryStep(s.position, dt, stretch, jerk);
    velMaxXy = positive(p, "MPC_XY_VEL_MAX");
    s.position = jerkTrajectoryPlan(s.position, velSp, [velMaxXy; velMaxXy; maxZ], [accXy; accXy; accZ], jerk);

    % heading: plan first, then step (HeadingSmoothing::update)
    rateMax = frames.degToRad(positive(p, "MPC_YAWRAUTO_MAX"));
    rateAcc = frames.degToRad(positive(p, "MPC_YAWRAUTO_ACC"));
    s.heading = jerkTrajectoryPlan(s.heading, s.heading.v + wrap(yaw - s.heading.v), 2 * pi, rateMax, rateAcc);
    s.heading = jerkTrajectoryStep(s.heading, dt, 1, rateAcc);
    s.heading.v = wrap(s.heading.v);
    s.heading.v0 = s.heading.v;

    traj_sp = struct("timestamp", lpos.timestamp, "position", s.position.x, "velocity", s.position.v, ...
        "acceleration", s.position.a, "yaw", s.heading.v, "yawspeed", s.heading.a);
end

function v = stoppingSpeed(jerk, acc, distance)
% math::trajectory::computeMaxSpeedFromDistance with final speed 0
    b = 4 * acc ^ 2 / jerk;
    v = 0.5 * (-b + sqrt(b ^ 2 + 8 * acc * distance));
end

function x = positive(p, name)
    x = pxParam(p, name);
    if ~(x > 0)
        error("ctrl:params", "%s must be above 0.", name);
    end
end

function a = wrap(a)
% matrix::wrap_pi, to [-pi, pi)
    if a < -pi || a >= pi
        a = a - 2 * pi * floor((a + pi) / (2 * pi));
    end
end
