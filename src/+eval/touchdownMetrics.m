function m = touchdownMetrics(time_s, state, contact, flight_time_s, landed_time_s, landed)
%TOUCHDOWNMETRICS First foot contact after a flight, its vertical speed and the time to landed (issue #57).
%   m = eval.touchdownMetrics(time_s, state, contact, flight_time_s, landed_time_s, landed) takes the truth state (Nx13) at
%   the plant step, the ground contact parameters (config/vehicle/ground_contact_params.m), a time at which the vehicle is
%   in the air (s, the search starts there), and the land detector flag (Kx1 logical at the times landed_time_s, s). Fields:
%     contact_s        first plant step with a foot contact force, from plant.contactWrench on the logged state (not from
%                      the logged in_contact, which is sampled at 2 ms), s
%     contact_vz_m_s   vertical velocity at that step, m/s, down positive
%     landed_after_s   first landed sample at or after the contact minus contact_s, s; Inf if it never lands
%   Error ids: eval:input (sizes, already in contact at flight_time_s), eval:noContact.
    tiny = 1e-9;   % s, far below a sample
    if isempty(time_s) || ~iscolumn(time_s) || ~isequal(size(state), [numel(time_s) 13]) || ~all(isfinite([time_s, state]), "all") ...
            || ~all(diff(time_s) > 0) || ~iscolumn(landed_time_s) || ~all(isfinite(landed_time_s)) ...
            || ~islogical(landed) || ~isequal(size(landed), size(landed_time_s))
        error("eval:input", "time_s must be ascending, state Nx13, landed_time_s and landed Kx1 (landed logical), all finite.");
    end
    if ~isscalar(flight_time_s) || ~(flight_time_s >= time_s(1) - tiny)
        error("eval:input", "flight_time_s must lie inside the log.");
    end
    first = find(time_s >= flight_time_s - tiny, 1);
    if isempty(first) || inContact(state(first, :), contact)
        error("eval:input", "the vehicle must be in the air at flight_time_s.");
    end
    k = first;
    while ~inContact(state(k, :), contact)
        k = k + 1;
        if k > numel(time_s)
            error("eval:noContact", "no foot contact after %g s.", flight_time_s);
        end
    end
    m.contact_s = time_s(k);
    m.contact_vz_m_s = state(k, 6);
    down = find(landed & landed_time_s >= m.contact_s - tiny, 1);
    if isempty(down)
        m.landed_after_s = Inf;
    else
        m.landed_after_s = max(0, landed_time_s(down) - m.contact_s);
    end
end

function touching = inContact(row, contact)
    touching = any(plant.contactWrench(row', contact) ~= 0);
end
