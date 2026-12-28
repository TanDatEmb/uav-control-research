function s = landDetectorInit(p, in_air)
%LANDDETECTORINIT Initial state of ctrl.landDetector.
%   s = ctrl.landDetectorInit(p, in_air) with p the parameter struct of ctrl.landDetector and in_air logical: false starts
%   with ground contact, maybe landed and landed true (PX4 start), true with all three false.
%   State (fixed fields, spec D8): one hysteresis each for freefall, ground_contact, maybe_landed, landed and min_thrust;
%   the last hover thrust estimate (0 = none yet; a NaN in a start value stops code generation, #183), its time, whether it
%   still counts, and whether a descent was commanded.
%   Error ids: ctrl:params, ctrl:input.
    landDetectorParams(p);
    if ~islogical(in_air) || ~isscalar(in_air)
        error("ctrl:input", "in_air must be a logical scalar.");
    end
    down = ~in_air;
    s = struct("freefall", hysteresis(false, 300000), "ground_contact", hysteresis(down, 333333), ...
        "maybe_landed", hysteresis(down, 333333), "landed", hysteresis(down, 333333), ...
        "min_thrust", hysteresis(false, 8000000), ...
        "hover_thrust", 0, "hover_us", uint64(0), "hover_known", false, "descend", false);
end

function h = hysteresis(state, from_false_us)
    h = struct("state", state, "requested", state, "last_us", uint64(0), "from_false_us", uint64(from_false_us), ...
        "from_true_us", uint64(0));
end
