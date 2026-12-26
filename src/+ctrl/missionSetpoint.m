function [traj_sp, att_sp, offboard_control_mode, actuator_armed, s] = missionSetpoint(lpos, land_detected, s, p, m, dt)
%MISSIONSETPOINT Offboard setpoints of a flight in segments, with the arming of ctrl.flightSequencer (50 Hz).
%   [traj_sp, att_sp, offboard_control_mode, actuator_armed, s] = ctrl.missionSetpoint(lpos, land_detected, s, p, m, dt)
%     lpos            VehicleLocalPosition; timestamp (uint64 us since sim start) is the mission time, x y z of the first
%                     call are home
%     land_detected   VehicleLandDetected (landed)
%     s               state from ctrl.missionSetpointInit, returned updated
%     p               PX4 parameters: those of ctrl.gotoStep
%     m               segments from ctrl.missionTable
%     dt              s
%   traj_sp           TrajectorySetpoint of the segment, NaN = not controlled; all NaN in an attitude segment
%   att_sp            VehicleAttitudeSetpoint of an attitude segment, else level with zero thrust (not to be used)
%   offboard_control_mode   OffboardControlMode: which setpoints are set, as PX4 fills it from a trajectory setpoint; attitude
%                     is true in an attitude segment only, then att_sp replaces the output of the position controller
%   actuator_armed    ActuatorArmed: arms once at arm_time_s, disarms COM_DISARM_LAND after the landing, as ctrl.flightSequencer
%   The setpoints step at the start of a segment, as PX4 v1.18.0 does with offboard setpoints: mc_pos_control reads
%   trajectory_setpoint without smoothing. A shaped segment goes through ctrl.gotoStep, which starts at the vehicle when the
%   segment before was not shaped.
%   Error ids: ctrl:input, ctrl:params.
    if ~isstruct(lpos) || ~isfield(lpos, "timestamp") || ~isa(lpos.timestamp, "uint64") || ~isstruct(land_detected) ...
            || ~isfield(land_detected, "landed") || ~islogical(land_detected.landed) || ~isscalar(land_detected.landed)
        error("ctrl:input", "lpos and land_detected must be VehicleLocalPosition and VehicleLandDetected structs.");
    end
    now = lpos.timestamp;
    landed = land_detected.landed;
    here = [lpos.x; lpos.y; lpos.z];
    if s.segment == 0
        s.home = here;
    end

    % arming and disarming: the rules of ctrl.flightSequencer
    if ~s.arm_done && now >= util.timeSToUs(m.arm_time_s)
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

    i = sum(now >= util.timeSToUs(m.start_s));
    if i ~= s.segment
        s.segment = i;
        s.origin = s.home;
        if m.from_here(i)
            s.origin = here;
        end
    end

    traj_sp = struct("timestamp", now, "position", NaN(3, 1), "velocity", NaN(3, 1), "acceleration", NaN(3, 1), ...
        "yaw", NaN, "yawspeed", NaN);
    att_sp = struct("timestamp", now, "yaw_sp_move_rate", 0, "q_d", [1; 0; 0; 0], "thrust_body", zeros(3, 1));
    if m.attitude_on(i)
        s.goto_state.active = false;
        att_sp.q_d = m.q_d(:, i);
        att_sp.thrust_body = [0; 0; -m.thrust(i)];
    elseif m.shaped(i)
        [traj_sp, s.goto_state] = ctrl.gotoStep(lpos, s.origin + m.position_m(:, i), m.yaw_rad(i), s.goto_state, p, dt);
    else
        s.goto_state.active = false;
        for axis = 1:3
            if m.position_on(axis, i), traj_sp.position(axis) = s.origin(axis) + m.position_m(axis, i); end
            if m.velocity_on(axis, i), traj_sp.velocity(axis) = m.velocity_m_s(axis, i); end
            if m.acceleration_on(axis, i), traj_sp.acceleration(axis) = m.acceleration_m_s2(axis, i); end
        end
        traj_sp.yaw = m.yaw_rad(i);
    end
    offboard_control_mode = struct("timestamp", now, "position", any(isfinite(traj_sp.position)), ...
        "velocity", any(isfinite(traj_sp.velocity)), "acceleration", any(isfinite(traj_sp.acceleration)), ...
        "attitude", m.attitude_on(i));
    actuator_armed = struct("timestamp", now, "armed", s.armed, "lockdown", false, "kill", false);
end
