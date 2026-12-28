function [land_detected, s] = landDetector(lpos, ang_vel, accel, thrust_sp, traj_sp, armed, hover_thrust, s, p)
%LANDDETECTOR Ground contact, maybe landed and landed (PX4 v1.18.0 land_detector/MulticopterLandDetector.cpp).
%   [land_detected, s] = ctrl.landDetector(lpos, ang_vel, accel, thrust_sp, traj_sp, armed, hover_thrust, s, p)
%     lpos          VehicleLocalPosition; timestamp (uint64 us) drives every hysteresis
%     ang_vel       VehicleAngularVelocity (rad/s, FRD); roll and pitch rate count as rotation
%     accel         VehicleAcceleration, specific force; its norm below 2 m/s^2 is free fall
%     thrust_sp     VehicleThrustSetpoint; throttle is -xyz(3), NaN counts as 0
%     traj_sp       TrajectorySetpoint; a descent is commanded when velocity(3) >= 1.1 z_vel_max
%     armed         logical; disarmed is landed (through the hysteresis)
%     hover_thrust  normalised hover thrust estimate, NaN = none now. The last one stays (MPC_THR_HOVER before the first).
%                   The low-throttle share is 0.6 until 1 s after the last estimate, or to the end of a descent in which
%                   it was lost, else 0.3
%     s             state from ctrl.landDetectorInit, returned updated
%     p             PX4 parameters MPC_THR_MIN, MPC_THR_HOVER, MPC_LAND_SPEED, MPC_LAND_CRWL, LNDMC_Z_VEL_MAX,
%                   LNDMC_XY_VEL_MAX (m/s), LNDMC_ROT_MAX (deg/s)
%   land_detected   VehicleLandDetected bus struct
%   The states build on each other in the order ground contact, maybe landed, landed, each after 1/3 s. Once landed, the
%   vertical speed and rotation thresholds are 2.5 times wider. Without a valid vertical velocity, maybe landed needs
%   8 s of minimum thrust instead of ground contact. The close-to-ground check is skipped (no distance sensor).
%   Error ids: ctrl:input, ctrl:params.
    checkInputs(lpos, ang_vel, accel, thrust_sp, traj_sp, armed, hover_thrust);
    g = landDetectorParams(p);
    now = lpos.timestamp;
    widen = 1;
    if s.landed.state
        widen = 2.5;
    end

    s.freefall = hysteresisStep(s.freefall, vecNorm(accel.xyz) < 2, now);

    verticalLimit = widen * g.z_vel_max;
    vertical = ~(lpos.v_z_valid && abs(lpos.vz) < verticalLimit) && ~(lpos.z_valid && abs(lpos.z_deriv) < verticalLimit);
    horizontal = lpos.v_xy_valid && hypot(lpos.vx, lpos.vy) > g.xy_vel_max;
    throttle = -thrust_sp.xyz(3);
    if isnan(throttle)
        throttle = 0;
    end
    if isfinite(hover_thrust)
        s.hover_thrust = hover_thrust;
        s.hover_us = now;
    end
    recent = isfinite(s.hover_thrust) && now - s.hover_us < uint64(1000000);
    if ~s.descend || recent
        s.hover_known = recent;
    end
    hover = g.thr_hover;
    if isfinite(s.hover_thrust)
        hover = s.hover_thrust;
    end
    share = 0.3;
    if s.hover_known
        share = 0.6;
    end
    low = throttle <= g.thr_min + (hover - g.thr_min) * share;
    descend = isfinite(traj_sp.velocity(3)) && traj_sp.velocity(3) >= 1.1 * g.z_vel_max;
    s.descend = descend;
    contact = low;
    if ~s.maybe_landed.state && ~s.landed.state
        contact = contact && descend;
    end
    s.ground_contact = hysteresisStep(s.ground_contact, ~armed || (contact && ~horizontal && ~vertical), now);

    minimum = throttle <= g.thr_min + (hover - g.thr_min) * 0.1;
    s.min_thrust = hysteresisStep(s.min_thrust, minimum, now);
    rotation = vecNorm(ang_vel.xyz(1:2)) > widen * g.rot_max;
    if lpos.v_z_valid
        supported = s.ground_contact.state;
    else
        supported = s.min_thrust.state;
    end
    s.maybe_landed = hysteresisStep(s.maybe_landed, ...
        ~armed || (minimum && ~s.freefall.state && ~rotation && supported), now);
    s.landed = hysteresisStep(s.landed, ~armed || s.maybe_landed.state, now);

    land_detected = struct("timestamp", now, "ground_contact", s.ground_contact.state, ...
        "maybe_landed", s.maybe_landed.state, "landed", s.landed.state, "has_low_throttle", low, ...
        "vertical_movement", vertical, "horizontal_movement", horizontal, "rotational_movement", rotation);
end

function checkInputs(lpos, ang_vel, accel, thrust_sp, traj_sp, armed, hover_thrust)
    if ~isstruct(lpos) || ~isfield(lpos, "timestamp") || ~isfield(lpos, "v_xy_valid") || ~isfield(lpos, "v_z_valid") ...
            || ~isfield(lpos, "z_valid") || ~isfield(lpos, "vx") || ~isfield(lpos, "vy") || ~isfield(lpos, "vz") ...
            || ~isfield(lpos, "z_deriv") || ~isa(lpos.timestamp, "uint64")
        error("ctrl:input", "lpos must be a VehicleLocalPosition struct.");
    end
    if ~isstruct(ang_vel) || ~isfield(ang_vel, "xyz") || ~isstruct(accel) || ~isfield(accel, "xyz") ...
            || ~isstruct(thrust_sp) || ~isfield(thrust_sp, "xyz") || ~isstruct(traj_sp) || ~isfield(traj_sp, "velocity")
        error("ctrl:input", "ang_vel, accel, thrust_sp and traj_sp must be their bus structs.");
    end
    if numel(ang_vel.xyz) ~= 3 || numel(accel.xyz) ~= 3 || numel(thrust_sp.xyz) ~= 3 || numel(traj_sp.velocity) ~= 3
        error("ctrl:input", "The vector fields must be 3x1.");
    end
    if ~islogical(armed) || ~isscalar(armed) || ~isa(hover_thrust, "double") || ~isscalar(hover_thrust)
        error("ctrl:input", "armed must be a logical scalar and hover_thrust a double scalar.");
    end
end
