function s = commandLinkStepInit(dt)
%COMMANDLINKSTEPINIT Initial state of propulsion.commandLinkStep.
%   s = propulsion.commandLinkStepInit(dt) with dt the step in s, a whole part of 0.010 s. Fields:
%     command_history_rad_s  16xK, rad/s, the last K = 0.010 / dt commands, the newest first (0). The size holds the longest
%                            delay whatever the delay is, so that another delay does not change the state.
%     started                false until the first step has filled the history with its command
%   Error id: propulsion:input.
    longestDelay = 0.010;   % s
    if ~isa(dt, "double") || ~isscalar(dt) || ~isreal(dt) || ~isfinite(dt) || dt <= 0 ...
            || abs(longestDelay / dt - round(longestDelay / dt)) > 1e-6
        error("propulsion:input", "dt must be a positive double scalar and a whole part of 0.010 s.");
    end
    s = struct("command_history_rad_s", zeros(16, round(longestDelay / dt)), "started", false);
end
