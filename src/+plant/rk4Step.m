function xNext = rk4Step(x, forceBody, torqueBody, dt, params, contact)
%RK4STEP Advance the 6-DOF rigid-body state one fixed step with classic RK4 (ADR-0001).
%   xNext = plant.rk4Step(x, forceBody, torqueBody, dt, params[, contact]) integrates with forceBody
%   [3x1, N, FRD] and torqueBody [3x1, N m, FRD] held constant over dt [s, > 0], for state
%   x = [pos_ned_m(3); vel_ned_m_s(3); q_wb(4); rates_rad_s(3)] and parameter struct params
%   (mass_kg [kg], inertia_kg_m2 [kg m^2, FRD], gravity_m_s2 [m/s^2]).
%   Normalises q_wb ONCE after the full step with frames.quatNormalize (not per stage).
%   forceBody and torqueBody are held constant over the step. With the optional contact struct
%   (config/vehicle/ground_contact_params.m) the ground-contact wrench of plant.contactWrench is
%   evaluated from the stage state at every RK4 stage and added to them.
%   Error ids: plant:type, plant:size, plant:nonfinite (inputs, or a diverging state), plant:dt,
%   plant:quaternion (x(7:10) not unit, |q| - 1 above 1e-6), plant:params, plant:contact.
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
    withContact = nargin >= 6;
    cp = noContactParams();   % one struct type on both paths (code generation)
    if nargin >= 6
        cp = validateContactParams(contact);
    end

    k1 = stage(x);
    k2 = stage(x + 0.5 * dt * k1);
    k3 = stage(x + 0.5 * dt * k2);
    k4 = stage(x + dt * k3);

    xNext = x + (dt / 6) * (k1 + 2 * k2 + 2 * k3 + k4);
    if ~all(isfinite(xNext))
        error("plant:nonfinite", "The state became non-finite (step too large or diverging).");
    end
    xNext(7:10) = frames.quatNormalize(xNext(7:10));

    function dx = stage(xs)
        F = forceBody;
        T = torqueBody;
        if withContact
            [Fc, Tc] = contactWrenchCore(xs, cp);
            F = F + Fc;
            T = T + Tc;
        end
        dx = rigidBodyDerivativeCore(xs, F, T, m, I, g);
    end
end

function cp = noContactParams()
%NOCONTACTPARAMS Placeholder with the fields of validateContactParams, never read without contact.
    feet = zeros(3, 1);
    coder.varsize("feet", [3 Inf], [0 1]);   % the foot count N of the real contact struct is not known here
    cp = struct("feet", feet, "k", 1, "c", 0, "ramp", 1, "groundZ", 0, "mu", 0, "vs", 1);
end
