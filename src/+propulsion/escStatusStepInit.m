function s = escStatusStepInit(p_esc_status, dt)
%ESCSTATUSSTEPINIT Initial state of propulsion.escStatusStep, checks the parameters.
%   s = propulsion.escStatusStepInit(p_esc_status, dt)
%     p_esc_status  esc_status_params (config/vehicle/esc_status_params.m): period > 0 and 0 <= delay <= period, both whole
%                   steps of dt
%     dt            s, > 0 (0.25 ms in the plant rate group)
%   s: esc_status (EscStatus bus, all zero until the first publication, as in PX4), sampled (12x1 EscReport, the sample on
%   its way), in_transit (logical).
%   Error ids: propulsion:input, propulsion:params.
    if ~isRealScalar(dt) || dt <= 0
        error("propulsion:input", "dt must be a finite positive double scalar.");
    end
    if p_esc_status.level.esc_status ~= propulsion.EscStatusModel.can ...
            && p_esc_status.level.esc_status ~= propulsion.EscStatusModel.none
        error("propulsion:params", "This ESC telemetry level is not implemented.");
    end
    if ~isRealScalar(p_esc_status.esc_status_period_s) || ~isRealScalar(p_esc_status.esc_status_delay_s)
        error("propulsion:params", "esc_status_period_s and esc_status_delay_s must be finite real double scalars.");
    end
    steps = [p_esc_status.esc_status_period_s, p_esc_status.esc_status_delay_s] / dt;
    if ~all(isfinite(steps)) || any(abs(steps - round(steps)) > 1e-6) || round(steps(1)) < 1 || steps(2) < 0 ...
            || round(steps(2)) > round(steps(1))
        error("propulsion:params", ...
            "esc_status_period_s and esc_status_delay_s must be whole steps of dt with 0 <= delay <= period, period > 0.");
    end
    report = struct("timestamp", uint64(0), "esc_rpm", int32(0), "esc_voltage", 0, "esc_current", 0, ...
        "esc_temperature", 0, "motor_temperature", int16(0), "failures", uint16(0));
    reports = repmat(report, 12, 1);
    s = struct("esc_status", struct("timestamp", uint64(0), "counter", uint16(0), "esc_count", uint8(0), ...
        "esc_connectiontype", uint8(0), "esc_online_flags", uint16(0), "esc_armed_flags", uint16(0), "esc", reports), ...
        "sampled", reports, "in_transit", false);
end

function ok = isRealScalar(x)
    ok = isa(x, "double") && isscalar(x) && isreal(x) && all(isfinite(x));
end
