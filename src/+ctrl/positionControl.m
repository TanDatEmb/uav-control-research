function [att_sp, lpos_sp, valid, s] = positionControl(lpos, traj_sp, takeoff_state, speed_up, ground_contact, hover_thrust, s, p, dt)
%POSITIONCONTROL Position P and velocity PID to attitude and thrust setpoint (PX4 v1.18.0 multicopter position control).
%   [att_sp, lpos_sp, valid, s] = ctrl.positionControl(lpos, traj_sp, takeoff_state, speed_up, ground_contact, ...
%       hover_thrust, s, p, dt); one call is one MulticopterPositionControl::Run (20 ms).
%     lpos            VehicleLocalPosition bus struct (NED; heading must be finite)
%     traj_sp         TrajectorySetpoint bus struct; NaN = not controlled
%     takeoff_state   uint8 PX4 TAKEOFF_STATE: 1 disarmed, 2 spoolup, 3 ready for takeoff, 4 rampup, 5 flight
%     speed_up        m/s positive up, upward speed limit (the takeoff ramp of #55; MPC_Z_VEL_MAX_UP in flight);
%                     non-finite means MPC_Z_VEL_MAX_UP, never more than it
%     ground_contact  logical, from the land detector
%     hover_thrust    normalised hover thrust estimate, limited to [0.1, 0.9]; NaN = no estimate. Pass NaN unless the
%                     estimate is valid (PX4's estimator is not on the ground): as in PX4 it is applied in every takeoff
%                     state, so in rampup a held value other than MPC_THR_HOVER shifts the integrator at every call
%     s               state from ctrl.positionControlInit, returned updated
%     p               PX4 parameters verbatim (config/ctrl/px4_default_gains.m and MPC_THR_HOVER of the profile)
%     dt              s, clamped to [0.002, 0.04]
%   att_sp            VehicleAttitudeSetpoint bus struct (timestamp of lpos)
%   lpos_sp           the setpoints the controller used and produced: x y z (m), vx vy vz (m/s), acceleration (3x1,
%                     m/s^2), thrust (3x1 normalised, NED), yaw, yawspeed
%   valid             false when the input setpoint could not be used; the output is then the PX4 failsafe setpoint
%   Mirrors PositionControl.cpp (update, updateHoverThrust), ControlMath.cpp (limitTilt, constrainXY) and, from
%   MulticopterPositionControl.cpp, the state selection, velocity derivative filter, takeoff and ground-contact handling,
%   tilt limit slew (0.2 rad/s), vertical velocity blend and failsafe.
%   The hover estimate adjusts the integrator only when the previous acceleration setpoint is finite. As in PX4, a first
%   pass that fails only in its output (position valid, velocity not) has already integrated before the failsafe pass.
%   As in PX4, decoupling is not forced before takeoff or on ground contact: with MPC_ACC_DECOUPLE 0 the no-thrust setpoint
%   (acceleration [0 0 100]) puts body_z upside down, and limitTilt turns it to the current tilt limit toward +X NED (+pitch
%   at zero heading); the thrust stays at its minimum.
%   The thrust direction uses g and not g - a_z (MPC_ACC_DECOUPLE 1), so with a vertical acceleration setpoint a_z (NED) the
%   horizontal acceleration that results is the setpoint times 1 - a_z / g.
%   Error ids: ctrl:input, ctrl:params.
    checkInputs(lpos, traj_sp, takeoff_state, speed_up, ground_contact, hover_thrust, s, dt);
    g = positionParams(p);
    dt = min(max(dt, 0.002), 0.04);
    gravity = 9.80665;   % PX4 CONSTANTS_ONE_G, not the gravity of the plant

    if isfinite(hover_thrust) && hover_thrust ~= s.hover
        % keep the thrust: thrust = hover (a_z / g - 1) is unchanged when the integrator takes the difference
        previous = s.hover;
        s.hover = pxConstrain(hover_thrust, 0.1, 0.9);
        az = s.acc_sp_prev(3);
        if isfinite(az)
            s.vel_int(3) = s.vel_int(3) + (az - gravity) * previous / s.hover + gravity - az;
        end
    end

    [x, s] = vehicleStates(lpos, s, g.veld_tau, dt);

    flying = takeoff_state >= 5;
    if ~flying
        s.hover = pxConstrain(g.thr_hover, 0.1, 0.9);
    end
    sp = struct("pos", traj_sp.position, "vel", traj_sp.velocity, "acc", traj_sp.acceleration, ...
        "yaw", traj_sp.yaw, "yawspeed", traj_sp.yawspeed);
    if takeoff_state == 4 && isfinite(sp.vel(3))
        sp.acc(3) = NaN;   % no acceleration feed-forward against the takeoff ramp
    end
    if takeoff_state < 4 || (flying && ground_contact)
        sp = emptySetpoint();
        sp.acc = [0; 0; 100];   % high downward acceleration: no thrust
        s.vel_int = zeros(3, 1);
    end

    tiltTarget = g.tilt_lnd;
    minimumThrust = 0;
    if flying
        tiltTarget = g.tilt_air;
        minimumThrust = g.thr_min;
    end
    tiltStep = 0.2 * dt;
    s.tilt_limit = s.tilt_limit + pxConstrain(tiltTarget - s.tilt_limit, -tiltStep, tiltStep);
    speedUp = g.vel_up_max;
    if isfinite(speed_up)
        speedUp = pxMin(speed_up, g.vel_up_max);
    end
    lim = struct("vel_xy", g.vel_xy_max, "vel_up", speedUp, "vel_dn", pxMax(g.vel_dn_max, 0), "tilt", s.tilt_limit, ...
        "thr_min", pxMax(minimumThrust, 1e-3), "thr_max", g.thr_max);

    if ~isfinite(sp.pos(3)) && isfinite(sp.vel(3)) && abs(sp.vel(3)) > double(eps("single")) ...
            && isfinite(lpos.z_deriv) && lpos.z_valid && lpos.v_z_valid
        % vertical velocity control only: z_deriv weighs |vz_sp| / MPC_LAND_SPEED (at most 1), vz the rest
        w = pxMin(abs(sp.vel(3)) / g.land_speed, 1);
        x.vel(3) = lpos.z_deriv * w + lpos.vz * (1 - w);
    end
    if ~(all(isfinite(sp.vel(1:2))) || all(isfinite(sp.pos(1:2))))
        s.vel_int(1:2) = zeros(2, 1);
    end

    [out, s.vel_int, valid] = core(x, sp, lim, s.hover, s.vel_int, g, dt);
    if ~valid
        lim.vel_xy = g.vel_xy_max;
        lim.vel_up = g.vel_up_max;
        lim.vel_dn = g.vel_dn_max;
        [out, s.vel_int] = core(x, failsafeSetpoint(x, g.land_speed), lim, s.hover, s.vel_int, g, dt);
    end
    s.acc_sp_prev = out.acc;

    [q_d, thrust_body] = ctrl.thrustToAttitude(out.thr, out.yaw);
    att_sp = struct("timestamp", lpos.timestamp, "yaw_sp_move_rate", out.yawspeed, "q_d", q_d, "thrust_body", thrust_body);
    lpos_sp = struct("x", out.pos(1), "y", out.pos(2), "z", out.pos(3), "vx", out.vel(1), "vy", out.vel(2), "vz", out.vel(3), ...
        "acceleration", out.acc, "thrust", out.thr, "yaw", out.yaw, "yawspeed", out.yawspeed);
end

function [x, s] = vehicleStates(lpos, s, tau, dt)
% MulticopterPositionControl::set_vehicle_states: invalid quantities are NaN and reset the velocity derivative filter.
    x = struct("pos", NaN(3, 1), "vel", NaN(3, 1), "vel_dot", NaN(3, 1), "yaw", lpos.heading);
    if lpos.xy_valid && isfinite(lpos.x) && isfinite(lpos.y)
        x.pos(1:2) = [lpos.x; lpos.y];
    end
    if lpos.z_valid && isfinite(lpos.z)
        x.pos(3) = lpos.z;
    end
    xyValid = lpos.v_xy_valid && isfinite(lpos.vx) && isfinite(lpos.vy);
    ok = [xyValid; xyValid; lpos.v_z_valid && isfinite(lpos.vz)];
    v = [lpos.vx; lpos.vy; lpos.vz];
    alpha = dt / (dt + tau);
    for i = 1:3
        if ok(i)
            s.vel_deriv(i) = s.vel_deriv(i) + alpha * ((v(i) - s.vel_prev(i)) / dt - s.vel_deriv(i));
            s.vel_prev(i) = v(i);
            x.vel(i) = v(i);
            x.vel_dot(i) = s.vel_deriv(i);
        else
            s.vel_deriv(i) = 0;
            s.vel_prev(i) = 0;
        end
    end
end

function sp = emptySetpoint()
    sp = struct("pos", NaN(3, 1), "vel", NaN(3, 1), "acc", NaN(3, 1), "yaw", NaN, "yawspeed", NaN);
end

function sp = failsafeSetpoint(x, landSpeed)
% MulticopterPositionControl::generateFailsafeSetpoint: stop, or descend when the velocity is unknown.
    sp = emptySetpoint();
    if all(isfinite(x.vel(1:2)))
        sp.vel(1:2) = zeros(2, 1);
    else
        sp.acc(1:2) = zeros(2, 1);
        sp.vel(3) = landSpeed;
    end
    if isfinite(x.vel(3))
        if ~isfinite(sp.vel(3))
            sp.vel(3) = 0;
        end
    else
        sp.vel(3) = NaN;
        sp.acc(3) = 0.3;   % a bit below hover thrust
    end
end

function [out, velInt, valid] = core(x, sp, lim, hover, velInt, g, dt)
% PositionControl::update
    gravity = 9.80665;
    out = struct("pos", sp.pos, "vel", sp.vel, "acc", sp.acc, "thr", zeros(3, 1), "yaw", x.yaw, "yawspeed", 0);
    valid = inputValid(x, sp);
    if ~valid
        return
    end

    % _positionControl
    velPos = (sp.pos - x.pos) .* g.pos_p;
    vel = addIfNotNan(sp.vel, velPos);
    velPos(~isfinite(velPos)) = 0;
    vel(1:2) = constrainXY(velPos(1:2), vel(1:2) - velPos(1:2), lim.vel_xy);
    vel(3) = pxConstrain(vel(3), -lim.vel_up, lim.vel_dn);

    % _velocityControl
    velInt(3) = pxConstrain(velInt(3), -gravity, gravity);
    err = vel - x.vel;
    acc = addIfNotNan(sp.acc, err .* g.vel_p + velInt - x.vel_dot .* g.vel_d);

    % _accelerationControl
    specificForceZ = -gravity;
    if ~g.decouple
        specificForceZ = specificForceZ + acc(3);
    end
    bodyZ = [-acc(1); -acc(2); -specificForceZ];
    bodyZ = limitTilt(bodyZ / vecNorm(bodyZ), lim.tilt);
    thrustNedZ = acc(3) * (hover / gravity) - hover;
    collective = pxMin(thrustNedZ / bodyZ(3), -lim.thr_min);
    thr = bodyZ * collective;

    % vertical anti-windup
    if (thr(3) >= -lim.thr_min && err(3) >= 0) || (thr(3) <= -lim.thr_max && err(3) <= 0)
        err(3) = 0;
    end

    % vertical thrust first, keeping a horizontal margin
    thrXy = thr(1:2);
    normXy = vecNorm(thrXy);
    maxSquared = lim.thr_max ^ 2;
    allocatedXy = pxMin(normXy, g.xy_margin);
    thr(3) = pxMax(thr(3), -sqrt(maxSquared - allocatedXy ^ 2));
    restSquared = maxSquared - thr(3) ^ 2;
    maxXy = 0;
    if restSquared > 0
        maxXy = sqrt(restSquared);
    end
    if normXy > maxXy
        thr(1:2) = thrXy / normXy * maxXy;
    end

    % horizontal tracking anti-windup
    produced = thr(1:2) * (gravity / hover);
    if sum(acc(1:2) .^ 2) > sum(produced .^ 2)
        err(1:2) = err(1:2) - (2 / g.vel_p(1)) * (acc(1:2) - produced);
    end
    err(~isfinite(err)) = 0;
    velInt = velInt + err .* g.vel_i * dt;

    out.vel = vel;
    out.acc = acc;
    out.thr = thr;
    if isfinite(sp.yawspeed)
        out.yawspeed = sp.yawspeed;
    end
    if isfinite(sp.yaw)
        out.yaw = sp.yaw;
    end
    valid = all(isfinite(acc)) && all(isfinite(thr));
end

function valid = inputValid(x, sp)
% PositionControl::_inputValid
    finitePos = isfinite(sp.pos);
    finiteVel = isfinite(sp.vel);
    finiteAcc = isfinite(sp.acc);
    valid = all(finitePos | finiteVel | finiteAcc) && finitePos(1) == finitePos(2) && finiteVel(1) == finiteVel(2) ...
        && finiteAcc(1) == finiteAcc(2) && all(~finitePos | isfinite(x.pos)) ...
        && all(~finiteVel | (isfinite(x.vel) & isfinite(x.vel_dot)));
end

function a = addIfNotNan(a, b)
% ControlMath::addIfNotNanVector3f
    for i = 1:3
        if isfinite(a(i)) && isfinite(b(i))
            a(i) = a(i) + b(i);
        elseif ~isfinite(a(i))
            a(i) = b(i);
        end
    end
end

function v = constrainXY(v0, v1, maximum)
% ControlMath::constrainXY: limit |v0 + v1| and keep v0 (the position part) first.
    if vecNorm(v0 + v1) <= maximum
        v = v0 + v1;
    elseif vecNorm(v0) >= maximum
        v = v0 / vecNorm(v0) * maximum;
    elseif vecNorm(v1 - v0) < 0.001
        v = v0 / vecNorm(v0) * maximum;
    elseif vecNorm(v0) < 0.001
        v = v1 / vecNorm(v1) * maximum;
    else
        u = v1 / vecNorm(v1);
        m = dot(u, v0);
        c = dot(v0, v0) - maximum ^ 2;
        v = v0 + u * (-m + sqrt(m * m - c));
    end
end

function bodyZ = limitTilt(bodyZ, maxAngle)
% ControlMath::limitTilt about the world down axis
    down = [0; 0; 1];
    d = dot(bodyZ, down);
    angle = pxMin(acos(pxConstrain(d, -1, 1)), maxAngle);
    rejection = bodyZ - d * down;
    if sum(rejection .^ 2) < double(eps("single"))
        rejection(1) = 1;
    end
    bodyZ = cos(angle) * down + sin(angle) * (rejection / vecNorm(rejection));
end

function checkInputs(lpos, traj_sp, takeoff_state, speed_up, ground_contact, hover_thrust, s, dt)
    if ~isstruct(lpos) || ~isscalar(lpos) || ~isfield(lpos, "timestamp") || ~isfield(lpos, "xy_valid") ...
            || ~isfield(lpos, "z_valid") || ~isfield(lpos, "v_xy_valid") || ~isfield(lpos, "v_z_valid") ...
            || ~isfield(lpos, "x") || ~isfield(lpos, "y") || ~isfield(lpos, "z") || ~isfield(lpos, "vx") ...
            || ~isfield(lpos, "vy") || ~isfield(lpos, "vz") || ~isfield(lpos, "z_deriv") || ~isfield(lpos, "heading")
        error("ctrl:input", "lpos must be a VehicleLocalPosition struct.");
    end
    if ~isa(lpos.timestamp, "uint64") || ~isscalar(lpos.timestamp) || ~isFlag(lpos.xy_valid) || ~isFlag(lpos.z_valid) ...
            || ~isFlag(lpos.v_xy_valid) || ~isFlag(lpos.v_z_valid) || ~isDouble(lpos.x) || ~isDouble(lpos.y) ...
            || ~isDouble(lpos.z) || ~isDouble(lpos.vx) || ~isDouble(lpos.vy) || ~isDouble(lpos.vz) ...
            || ~isDouble(lpos.z_deriv) || ~isDouble(lpos.heading) || ~isfinite(lpos.heading)
        error("ctrl:input", "lpos has a wrong field type or size, or a non-finite heading.");
    end
    if ~isstruct(traj_sp) || ~isscalar(traj_sp) || ~isfield(traj_sp, "position") || ~isfield(traj_sp, "velocity") ...
            || ~isfield(traj_sp, "acceleration") || ~isfield(traj_sp, "yaw") || ~isfield(traj_sp, "yawspeed")
        error("ctrl:input", "traj_sp must be a TrajectorySetpoint struct.");
    end
    if ~isVector3(traj_sp.position) || ~isVector3(traj_sp.velocity) || ~isVector3(traj_sp.acceleration) ...
            || ~isDouble(traj_sp.yaw) || ~isDouble(traj_sp.yawspeed)
        error("ctrl:input", "traj_sp has a wrong field type or size.");
    end
    if ~isa(takeoff_state, "uint8") || ~isscalar(takeoff_state) || takeoff_state < 1 || takeoff_state > 5
        error("ctrl:input", "takeoff_state must be a uint8 from 1 to 5.");
    end
    if ~isDouble(speed_up) || ~isFlag(ground_contact) || ~isDouble(hover_thrust)
        error("ctrl:input", "speed_up and hover_thrust must be real double scalars, ground_contact a logical scalar.");
    end
    if ~isDouble(dt) || ~isfinite(dt) || ~(dt > 0)
        error("ctrl:input", "dt must be a finite real positive double scalar.");
    end
    if ~isstruct(s) || ~isscalar(s) || ~isfield(s, "vel_int") || ~isfield(s, "hover") || ~isfield(s, "acc_sp_prev") ...
            || ~isfield(s, "vel_prev") || ~isfield(s, "vel_deriv") || ~isfield(s, "tilt_limit")
        error("ctrl:input", "s must come from ctrl.positionControlInit.");
    end
    if ~isVector3(s.vel_int) || ~all(isfinite(s.vel_int)) || ~isDouble(s.hover) || ~(s.hover > 0) || ~isfinite(s.hover) ...
            || ~isVector3(s.acc_sp_prev) || ~isVector3(s.vel_prev) || ~all(isfinite(s.vel_prev)) ...
            || ~isVector3(s.vel_deriv) || ~all(isfinite(s.vel_deriv)) || ~isDouble(s.tilt_limit) ...
            || ~isfinite(s.tilt_limit) || ~(s.tilt_limit >= 0)
        error("ctrl:input", "s has a wrong field type, size or value.");
    end
end

function ok = isDouble(x)
    ok = isa(x, "double") && isreal(x) && isscalar(x);
end

function ok = isVector3(x)
    ok = isa(x, "double") && isreal(x) && isequal(size(x), [3 1]);
end

function ok = isFlag(x)
    ok = islogical(x) && isscalar(x);
end
