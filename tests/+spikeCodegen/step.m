function [y, s] = step(u, s, p, dt)
%STEP Dummy discrete controller for the codegen spike (issue #47): clamped first-order lag with a repo-style error id.
%   [y, s] = spikeCodegen.step(u, s, p, dt) with struct state s.x, struct parameters p.gain and p.limit, step dt [s].
%   Error id: spikeCodegen:input. Test support only; it lives under tests/ so no dummy sits in src/+ctrl.
    if ~isfinite(u)
        error("spikeCodegen:input", "u must be finite.");
    end
    s.x = s.x + dt * p.gain * (u - s.x);
    y = min(max(s.x, -p.limit), p.limit);
end
