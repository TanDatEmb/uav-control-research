function s = takeoffStepInit(p, in_air)
%TAKEOFFSTEPINIT Initial state of ctrl.takeoffStep.
%   s = ctrl.takeoffStepInit(p, in_air) with p the PX4 parameters (COM_SPOOLUP_TIME, s) and in_air logical: true starts
%   in flight (state 5, ramp complete, spool-up done), false on the ground disarmed (state 1, PX4 start).
%   State (fixed fields, spec D8): state (uint8 TAKEOFF_STATE), progress (ramp, 0 to 1), spool (spool-up hysteresis).
%   Error ids: ctrl:params, ctrl:input.
    spoolUs = util.timeSToUs(pxParam(p, "COM_SPOOLUP_TIME"));
    if ~islogical(in_air) || ~isscalar(in_air)
        error("ctrl:input", "in_air must be a logical scalar.");
    end
    state = uint8(1);
    progress = 0;
    if in_air
        state = uint8(5);
        progress = 1;
    end
    spool = struct("state", in_air, "requested", in_air, "last_us", uint64(0), "from_false_us", spoolUs, ...
        "from_true_us", uint64(0));
    s = struct("state", state, "progress", progress, "spool", spool);
end
