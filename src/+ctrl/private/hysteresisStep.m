function h = hysteresisStep(h, new_state, now_us)
%HYSTERESISSTEP One set_state_and_update of PX4 systemlib Hysteresis (v1.18.0).
%   h = hysteresisStep(h, new_state, now_us): h.state follows new_state once the request has held for h.from_false_us
%   (false to true) or h.from_true_us (true to false). h fields: state, requested (logical), last_us (time of the last new
%   request), from_false_us, from_true_us (all uint64, microseconds).
    if new_state ~= h.state
        if new_state ~= h.requested
            h.requested = new_state;
            h.last_us = now_us;
        end
    else
        h.requested = h.state;
    end
    if h.requested ~= h.state
        wait = h.from_false_us;
        if h.state
            wait = h.from_true_us;
        end
        % ADR-0004 D24: no raw uint64 arithmetic; the round trip through seconds is exact to the microsecond
        if now_us >= util.timeSToUs(util.timeUsToS(h.last_us) + util.timeUsToS(wait))
            h.state = h.requested;
        end
    end
end
