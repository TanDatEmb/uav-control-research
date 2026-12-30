function s = commandLinkStepInit(dt)
%COMMANDLINKSTEPINIT Initial state of propulsion.commandLinkStep.
%   s = propulsion.commandLinkStepInit(dt) with dt the step in s, 0.25 ms. Fields:
%     command_history_rad_s  16x40, rad/s, the last 0.010 s of commands, the newest first (0). The size holds the longest
%                            delay whatever the delay is, so that another delay does not change the state. It is a number and not
%                            0.010 / dt: dt comes from the tunable p, and a state without a fixed size in the generated code makes
%                            MATLAB R2025b exit when Fast Restart ends a run that never started (issue #354).
%     started                false until the first step has filled the history with its command
%   Error id: propulsion:input.
    longestDelay = 0.010;   % s
    count = 40;             % commands in it
    if ~isa(dt, "double") || ~isscalar(dt) || ~isreal(dt) || ~isfinite(dt) || dt <= 0 ...
            || abs(longestDelay / dt - count) > 1e-6
        error("propulsion:input", "dt must be 0.00025 s, a double scalar: the state holds 40 commands for a delay of up to 0.010 s.");
    end
    s = struct("command_history_rad_s", zeros(16, count), "started", false);
end
