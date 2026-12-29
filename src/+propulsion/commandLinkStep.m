function [esc_command_rad_s, s] = commandLinkStep(command_rad_s, s, p_propulsion, dt)
%COMMANDLINKSTEP Transport delay of the speed command on its way to the ESC (model block command_link, issue #353).
%   [esc_command_rad_s, s] = propulsion.commandLinkStep(command_rad_s, s, p_propulsion, dt)
%     command_rad_s  16x1, actuator_outputs.output in rad/s
%     s              state from propulsion.commandLinkStepInit(dt), returned updated
%     p_propulsion   command_delay_s: 0 to 0.010 s, a multiple of dt
%     dt             s, > 0
%   esc_command_rad_s is the command of command_delay_s earlier, for all 16 slots. With 0 it is the input itself and s stays
%   as it is. Before the first step the command counts as constant at its first value, so a flight that starts in the
%   air has no gap in it. The delay comes on top of the 2 ms between allocator and ESC (block cmd_delay).
%   Error ids: propulsion:input, propulsion:params.
    if ~isa(command_rad_s, "double") || ~isreal(command_rad_s) || ~isequal(size(command_rad_s), [16 1])
        error("propulsion:input", "The command must be a real 16x1 double.");
    end
    if ~isstruct(s) || ~isscalar(s) || ~isfield(s, "command_history_rad_s") || ~isfield(s, "started") ...
            || ~isa(s.command_history_rad_s, "double") || size(s.command_history_rad_s, 1) ~= 16 ...
            || ~islogical(s.started) || ~isscalar(s.started)
        error("propulsion:input", "s must be the state of propulsion.commandLinkStepInit.");
    end
    if ~isa(dt, "double") || ~isscalar(dt) || ~isreal(dt) || ~isfinite(dt) || dt <= 0 ...
            || abs(0.010 / dt - size(s.command_history_rad_s, 2)) > 1e-6
        error("propulsion:input", "dt must be the positive step in s that made the state (propulsion.commandLinkStepInit).");
    end
    if ~isstruct(p_propulsion) || ~isscalar(p_propulsion) || ~isfield(p_propulsion, "command_delay_s")
        error("propulsion:params", "p_propulsion needs command_delay_s (config/vehicle/rotor_params.m).");
    end
    delay = p_propulsion.command_delay_s;
    if ~isa(delay, "double") || ~isscalar(delay) || ~isreal(delay) || ~isfinite(delay) || delay < 0
        error("propulsion:params", "command_delay_s must be a finite real double scalar >= 0.");
    end
    steps = round(delay / dt);
    if steps > size(s.command_history_rad_s, 2) || abs(delay / dt - steps) > 1e-6
        error("propulsion:params", "command_delay_s must be at most 0.010 s and a multiple of the step.");
    end
    esc_command_rad_s = command_rad_s;
    if steps > 0
        if ~s.started
            s.command_history_rad_s = repmat(command_rad_s, 1, size(s.command_history_rad_s, 2));
            s.started = true;
        end
        esc_command_rad_s = s.command_history_rad_s(:, steps);
        s.command_history_rad_s = [command_rad_s, s.command_history_rad_s(:, 1:end - 1)];
    end
end
