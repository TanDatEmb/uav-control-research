function s = motorStepInit(p, omega0_rad_s)
%MOTORSTEPINIT Initial state of propulsion.motorStep: four rotors, at rest (disarmed) unless omega0_rad_s is given.
%   s = propulsion.motorStepInit(p) or propulsion.motorStepInit(p, omega0_rad_s) with omega0_rad_s a finite 4x1
%   double in [0, p.SIM_GZ_EC_MAX] (p is then checked for SIM_GZ_EC_MAX; motorStep checks the rest).
%   Error ids: propulsion:input, propulsion:params.
    s = struct("omega_rad_s", zeros(4, 1));   % rad/s, rotor speeds in motor order 1 to 4 (ADR-0002 D18)
    if nargin >= 2
        if ~isstruct(p) || ~isscalar(p) || ~isfield(p, "SIM_GZ_EC_MAX") || ~isa(p.SIM_GZ_EC_MAX, "double") ...
                || ~isscalar(p.SIM_GZ_EC_MAX) || ~isreal(p.SIM_GZ_EC_MAX) || ~isfinite(p.SIM_GZ_EC_MAX) || p.SIM_GZ_EC_MAX <= 0
            error("propulsion:params", "p.SIM_GZ_EC_MAX must be a finite positive real double scalar.");
        end
        if ~isa(omega0_rad_s, "double") || ~isreal(omega0_rad_s) || ~isequal(size(omega0_rad_s), [4 1]) ...
                || ~all(isfinite(omega0_rad_s)) || any(omega0_rad_s < 0) || any(omega0_rad_s > p.SIM_GZ_EC_MAX)
            error("propulsion:input", "omega0_rad_s must be a finite real 4x1 double in [0, p.SIM_GZ_EC_MAX].");
        end
        s.omega_rad_s = omega0_rad_s;
    end
end
