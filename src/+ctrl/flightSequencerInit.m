function s = flightSequencerInit(p, sc)
%FLIGHTSEQUENCERINIT Initial state of ctrl.flightSequencer.
%   s = ctrl.flightSequencerInit(p, sc) with p the PX4 parameter COM_DISARM_LAND (s) and sc the scenario
%   (config/scenario_first_flight.m): arm_time_s (s), phase_end_s (1x3 s, ascending), offset_m (3x3 m NED from home, one
%   column per position phase) and land_speed_m_s (m/s, down).
%   State (fixed fields, spec D8): home (3x1, latched by the first step), home_set, armed, arm_done, taken_off,
%   landed_prev, disarm (hysteresis on landed).
%   Error id: ctrl:params.
    disarmUs = util.timeSToUs(pxParam(p, "COM_DISARM_LAND"));
    pxParam(sc, "arm_time_s");
    pxParam(sc, "land_speed_m_s");
    if ~isfield(sc, "phase_end_s") || ~isfield(sc, "offset_m") || ~isequal(size(sc.phase_end_s), [1 3]) ...
            || ~isequal(size(sc.offset_m), [3 3]) || ~all(isfinite(sc.phase_end_s)) || ~all(isfinite(sc.offset_m(:))) ...
            || any(sc.phase_end_s < 0) || any(diff(sc.phase_end_s) <= 0)
        error("ctrl:params", "sc needs phase_end_s (1x3 ascending) and offset_m (3x3).");
    end
    disarm = struct("state", false, "requested", false, "last_us", uint64(0), "from_false_us", disarmUs, ...
        "from_true_us", uint64(0));
    s = struct("home", zeros(3, 1), "home_set", false, "armed", false, "arm_done", false, "taken_off", false, ...
        "landed_prev", false, "disarm", disarm);
end
