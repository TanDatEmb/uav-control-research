function [traj_sp, actuator_armed, s] = flightSequencer(lpos, land_detected, s, p, sc) %#ok<INUSD> p is used at Init
%FLIGHTSEQUENCER Commander stand-in and offboard setpoints of the first flight (50 Hz).
%   [traj_sp, actuator_armed, s] = ctrl.flightSequencer(lpos, land_detected, s, p, sc)
%     lpos            VehicleLocalPosition; timestamp (uint64 us since sim start) is the scenario time, x y z of the
%                     first call are home
%     land_detected   VehicleLandDetected (landed)
%     s               state from ctrl.flightSequencerInit, returned updated
%     p, sc           as ctrl.flightSequencerInit
%   traj_sp           TrajectorySetpoint: position home + offset_m(:, i) in phase i (yaw 0, yawspeed NaN); after
%                     phase_end_s(3) the last x and y are held and z descends at land_speed_m_s (position z NaN)
%   actuator_armed    ActuatorArmed: arms once at arm_time_s and never again. A takeoff is seen when landed goes from true
%                     to false while armed; after one, COM_DISARM_LAND of landed disarms (PX4 commander auto disarm).
%   Error id: ctrl:input.
    if ~isstruct(lpos) || ~isfield(lpos, "timestamp") || ~isfield(lpos, "x") || ~isfield(lpos, "y") ...
            || ~isfield(lpos, "z") || ~isa(lpos.timestamp, "uint64") || ~isstruct(land_detected) ...
            || ~isfield(land_detected, "landed") || ~islogical(land_detected.landed) || ~isscalar(land_detected.landed)
        error("ctrl:input", "lpos and land_detected must be VehicleLocalPosition and VehicleLandDetected structs.");
    end
    now = lpos.timestamp;
    landed = land_detected.landed;
    if ~s.home_set
        s.home = [lpos.x; lpos.y; lpos.z];
        s.home_set = true;
    end

    if ~s.arm_done && now >= util.timeSToUs(sc.arm_time_s)
        s.armed = true;
        s.arm_done = true;
    end
    if s.armed && s.landed_prev && ~landed
        s.taken_off = true;
    end
    if s.taken_off
        s.disarm = hysteresisStep(s.disarm, landed, now);
        if s.disarm.state
            s.armed = false;
        end
    end
    s.landed_prev = landed;

    phase = 1 + sum(now >= util.timeSToUs(sc.phase_end_s));
    position = s.home + sc.offset_m(:, min(phase, 3));
    velocity = NaN(3, 1);
    if phase == 4
        position(3) = NaN;
        velocity(3) = sc.land_speed_m_s;
    end
    traj_sp = struct("timestamp", now, "position", position, "velocity", velocity, "acceleration", NaN(3, 1), ...
        "yaw", 0, "yawspeed", NaN);
    actuator_armed = struct("timestamp", now, "armed", s.armed, "lockdown", false, "kill", false);
end
