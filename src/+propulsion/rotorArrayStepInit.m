function s = rotorArrayStepInit(p_rotor, omega0_rad_s)
%ROTORARRAYSTEPINIT Initial 1x12 state of propulsion.rotorArrayStep.
%   s = propulsion.rotorArrayStepInit(p_rotor, omega0_rad_s): slots 1..N (N = numel(p_rotor), 1 to 12) start at
%   omega0_rad_s (rad/s, finite, >= 0; a scalar or an Nx1 vector), slots N+1..12 at rest. Every slot holds the
%   superset state of propulsion.rotorStepInit (fixed size, so a persistent in the model block has a fixed size).
%   Error id: propulsion:input.
    n = numel(p_rotor);
    if ~isstruct(p_rotor) || n < 1 || n > 12
        error("propulsion:input", "p_rotor must be a struct array of 1 to 12 rotors.");
    end
    if ~isa(omega0_rad_s, "double") || ~(isscalar(omega0_rad_s) || isequal(size(omega0_rad_s), [n 1]))
        error("propulsion:input", "omega0_rad_s must be a double scalar or an Nx1 vector, N = numel(p_rotor).");
    end
    omega0 = omega0_rad_s .* ones(n, 1);
    s = repmat(propulsion.rotorStepInit(0), 1, 12);
    for i = 1:n
        s(i) = propulsion.rotorStepInit(omega0(i));
    end
end
