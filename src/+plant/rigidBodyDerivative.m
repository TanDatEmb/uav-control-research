function dx = rigidBodyDerivative(x, forceBody, torqueBody, params)
%RIGIDBODYDERIVATIVE Time derivative of the 6-DOF rigid-body state (ADR-0001).
%   dx = plant.rigidBodyDerivative(x, forceBody, torqueBody, params) computes dx/dt (13x1) for:
%     x          13x1 [pos_ned_m(3); vel_ned_m_s(3); q_wb(4); rates_rad_s(3)]
%                (NED m, NED m/s, Hamilton [w;x;y;z] body->world, FRD rad/s)
%     forceBody  3x1 body-frame net non-gravitational force [N, FRD]
%     torqueBody 3x1 body-frame net torque [N m, FRD]
%     params     struct with mass_kg [kg], inertia_kg_m2 [kg m^2, FRD], gravity_m_s2 [m/s^2]
%   Does not normalise the quaternion part of x or dx; the force rotation assumes a unit quaternion.
%   Error ids: plant:type, plant:size, plant:nonfinite, plant:params.
%   Doc: docs/live/math_body.m#rigid_body
    requireVector(x, [13 1], "x");
    requireVector(forceBody, [3 1], "forceBody");
    requireVector(torqueBody, [3 1], "torqueBody");
    [m, I, g] = validateRigidBodyParams(params);
    dx = rigidBodyDerivativeCore(x, forceBody, torqueBody, m, I, g);
end
