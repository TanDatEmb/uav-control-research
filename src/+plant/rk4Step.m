function xNext = rk4Step(x, forceBody, torqueBody, dt, params)
%RK4STEP Advance the 6-DOF rigid-body state one fixed step with classic RK4 (ADR-0001).
%   xNext = plant.rk4Step(x, forceBody, torqueBody, dt, params) integrates with forceBody
%   [3x1, N, FRD] and torqueBody [3x1, N m, FRD] held constant over dt [s, > 0], for state
%   x = [pos_ned_m(3); vel_ned_m_s(3); q_wb(4); rates_rad_s(3)] and parameter struct params
%   (mass_kg [kg], inertia_kg_m2 [kg m^2, FRD], gravity_m_s2 [m/s^2]).
%   Normalises q_wb ONCE after the full step with frames.quatNormalize (not per stage).
%   forceBody and torqueBody are held constant over the step: valid for piecewise-constant external
%   wrenches only. State-dependent forces (ground contact, drag) need a per-stage evaluation, decided
%   when they are added.
%   Error ids: plant:type, plant:size, plant:nonfinite (inputs, or a diverging state), plant:dt,
%   plant:quaternion (x(7:10) not unit, |q| - 1 above 1e-6), plant:params.
    requireVector(x, [13 1], "x");
    requireVector(forceBody, [3 1], "forceBody");
    requireVector(torqueBody, [3 1], "torqueBody");
    if ~isa(dt, "double") || ~isreal(dt) || issparse(dt) || ~isscalar(dt) || ~isfinite(dt) || ~(dt > 0)
        error("plant:dt", "dt must be a finite real positive scalar double.");
    end
    if abs(norm(x(7:10)) - 1) > 1e-6   % the force rotation assumes a unit quaternion (error ~ 2 (|q| - 1))
        error("plant:quaternion", "x(7:10) must be a unit quaternion (|q| within 1e-6 of 1).");
    end
    [m, I, g] = validateRigidBodyParams(params);

    k1 = rigidBodyDerivativeCore(x, forceBody, torqueBody, m, I, g);
    k2 = rigidBodyDerivativeCore(x + 0.5 * dt * k1, forceBody, torqueBody, m, I, g);
    k3 = rigidBodyDerivativeCore(x + 0.5 * dt * k2, forceBody, torqueBody, m, I, g);
    k4 = rigidBodyDerivativeCore(x + dt * k3, forceBody, torqueBody, m, I, g);

    xNext = x + (dt / 6) * (k1 + 2 * k2 + 2 * k3 + k4);
    if ~all(isfinite(xNext))
        error("plant:nonfinite", "The state became non-finite (step too large or diverging).");
    end
    xNext(7:10) = frames.quatNormalize(xNext(7:10));
end
