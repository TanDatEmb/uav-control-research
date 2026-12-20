function [takeoff_status, speed_up, s] = takeoffStep(armed, landed, traj_sp, lpos, s, p, dt)
%TAKEOFFSTEP Takeoff state machine and upward speed ramp (PX4 v1.18.0 mc_pos_control/Takeoff).
%   [takeoff_status, speed_up, s] = ctrl.takeoffStep(armed, landed, traj_sp, lpos, s, p, dt); one call is
%   updateTakeoffState followed by updateRamp (20 ms).
%     armed      logical, actuator_armed
%     landed     logical, from the land detector
%     traj_sp    TrajectorySetpoint: a takeoff is wanted while armed and the position z setpoint is above the vehicle, or
%                the velocity or acceleration z setpoint points up (NED, negative)
%     lpos       VehicleLocalPosition; timestamp (uint64 us) drives the spool-up time, z the takeoff request
%     s          state from ctrl.takeoffStepInit, returned updated
%     p          PX4 parameters COM_SPOOLUP_TIME (s), MPC_TKO_RAMP_T (s), MPC_Z_VEL_P_ACC, MPC_Z_VEL_MAX_UP (m/s)
%     dt         s, clamped to [0.002, 0.04]
%   takeoff_status  TakeoffStatus: 1 disarmed, 2 spoolup, 3 ready for takeoff, 4 rampup, 5 flight
%   speed_up        m/s positive up, the upward speed limit for ctrl.positionControl: below rampup
%                   -g / max(MPC_Z_VEL_P_ACC, 0.01) (negative: pushes down), ramped to MPC_Z_VEL_MAX_UP over
%                   MPC_TKO_RAMP_T in rampup, MPC_Z_VEL_MAX_UP in flight
%   Error ids: ctrl:input, ctrl:params.
    checkInputs(armed, landed, traj_sp, lpos, dt);
    speedMax = pxParam(p, "MPC_Z_VEL_MAX_UP");
    rampTime = pxParam(p, "MPC_TKO_RAMP_T");
    vzInit = -9.80665 / max(pxParam(p, "MPC_Z_VEL_P_ACC"), 0.01);   % PX4 CONSTANTS_ONE_G
    dt = min(max(dt, 0.002), 0.04);

    want = armed && ((isfinite(traj_sp.position(3)) && traj_sp.position(3) < lpos.z) ...
        || (isfinite(traj_sp.velocity(3)) && traj_sp.velocity(3) < 0) ...
        || (isfinite(traj_sp.acceleration(3)) && traj_sp.acceleration(3) < 0));

    % updateTakeoffState: each state falls through to the next in the same call
    s.spool = hysteresisStep(s.spool, armed, lpos.timestamp);
    if s.state == 1 && armed
        s.state = uint8(2);
    end
    if s.state == 2 && s.spool.state
        s.state = uint8(3);
    end
    if s.state == 3 && want
        s.state = uint8(4);
        s.progress = 0;
    end
    if s.state == 4 && s.progress >= 1
        s.state = uint8(5);
    end
    if s.state == 5 && landed
        s.state = uint8(3);
    end
    if ~armed
        s.state = uint8(1);
    end

    % updateRamp
    speed_up = speedMax;
    if s.state < 4
        speed_up = vzInit;
    elseif s.state == 4
        if rampTime > dt
            s.progress = s.progress + dt / rampTime;
        else
            s.progress = 1;
        end
        if s.progress < 1
            speed_up = vzInit + s.progress * (speedMax - vzInit);
        end
    end
    takeoff_status = struct("timestamp", lpos.timestamp, "takeoff_state", s.state);
end

function checkInputs(armed, landed, traj_sp, lpos, dt)
    if ~islogical(armed) || ~isscalar(armed) || ~islogical(landed) || ~isscalar(landed)
        error("ctrl:input", "armed and landed must be logical scalars.");
    end
    if ~isstruct(traj_sp) || ~isfield(traj_sp, "position") || ~isfield(traj_sp, "velocity") ...
            || ~isfield(traj_sp, "acceleration") || ~isstruct(lpos) || ~isfield(lpos, "timestamp") || ~isfield(lpos, "z")
        error("ctrl:input", "traj_sp and lpos must be TrajectorySetpoint and VehicleLocalPosition structs.");
    end
    if numel(traj_sp.position) ~= 3 || numel(traj_sp.velocity) ~= 3 || numel(traj_sp.acceleration) ~= 3 ...
            || ~isa(lpos.timestamp, "uint64") || ~isa(dt, "double") || ~isscalar(dt) || ~isreal(dt) || ~isfinite(dt) ...
            || ~(dt > 0)
        error("ctrl:input", "Setpoints must be 3x1, the timestamp uint64 and dt a finite double above 0.");
    end
end
