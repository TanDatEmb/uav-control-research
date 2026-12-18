function xNext = rk4Step(x, forceBody, torqueBody, dt, params)
%RK4STEP Advance the 6-DOF rigid-body state one fixed step with classic RK4 (ADR-0001).
%   xNext = plant.rk4Step(x, forceBody, torqueBody, dt, params) integrates with forceBody
%   [3x1, N, FRD] and torqueBody [3x1, N m, FRD] held constant over dt [s, > 0], for state
%   x = [pos_ned_m(3); vel_ned_m_s(3); q_wb(4); rates_rad_s(3)] and parameter struct params
%   (mass_kg [kg], inertia_kg_m2 [kg m^2, FRD], gravity_m_s2 [m/s^2]).
%   Normalises q_wb ONCE after the full step with frames.quatNormalize (not per stage).
%   Error ids: plant:type, plant:size, plant:nonfinite, plant:dt, plant:params; frames:zeroNorm if
%   the quaternion becomes zero.
    requireVector(x, [13 1], "x");
    requireVector(forceBody, [3 1], "forceBody");
    requireVector(torqueBody, [3 1], "torqueBody");
    if ~isa(dt, "double") || ~isreal(dt) || ~isscalar(dt) || ~isfinite(dt) || ~(dt > 0)
        error("plant:dt", "dt must be a finite real positive scalar double.");
    end
    [m, I, g] = validateRigidBodyParams(params);

    k1 = rigidBodyDerivativeCore(x, forceBody, torqueBody, m, I, g);
    k2 = rigidBodyDerivativeCore(x + 0.5 * dt * k1, forceBody, torqueBody, m, I, g);
    k3 = rigidBodyDerivativeCore(x + 0.5 * dt * k2, forceBody, torqueBody, m, I, g);
    k4 = rigidBodyDerivativeCore(x + dt * k3, forceBody, torqueBody, m, I, g);

    xNext = x + (dt / 6) * (k1 + 2 * k2 + 2 * k3 + k4);
    xNext(7:10) = frames.quatNormalize(xNext(7:10));
end
