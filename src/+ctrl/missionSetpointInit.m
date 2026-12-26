function s = missionSetpointInit(p)
%MISSIONSETPOINTINIT Initial state of ctrl.missionSetpoint.
%   s = ctrl.missionSetpointInit(p) with p the PX4 parameter COM_DISARM_LAND (s). Fields: home and origin (3x1 m NED), segment
%   (index of the latest one, 0 = none), armed, arm_done, taken_off, landed_prev, disarm (hysteresis on landed), goto_state.
%   Error id: ctrl:params.
    disarm = struct("state", false, "requested", false, "last_us", uint64(0), ...
        "from_false_us", util.timeSToUs(pxParam(p, "COM_DISARM_LAND")), "from_true_us", uint64(0));
    s = struct("home", zeros(3, 1), "origin", zeros(3, 1), "segment", 0, "armed", false, "arm_done", false, "taken_off", false, ...
        "landed_prev", false, "disarm", disarm, "goto_state", ctrl.gotoStepInit());
end
