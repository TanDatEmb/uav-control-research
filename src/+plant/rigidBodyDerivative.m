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
%   Home:
%     via | rigidBodyStep
%     order | 10
%     eq | \dot{\mathbf{p}} = \mathbf{v}
%     eq | \dot{\mathbf{v}} = g\,\mathbf{e}_3 + \frac{1}{m}\,R(q)\,\mathbf{f}_b
%     eq | \dot{q} = \frac{1}{2}\,q \otimes (0, \vec{\omega})
%     eq | I\,\dot{\vec{\omega}} = \vec{\tau}_b - \vec{\omega} \times (I\,\vec{\omega})
%     text | Position and velocity are NED, the quaternion turns the body (FRD) into the world, body rates are in FRD (ADR-0001). Gravity acts along down, the other forces are given in the body frame and rotated by $R(q)$.
%     sym | m | mass | kg | p.vehicle.mass_kg
%     sym | I | inertia matrix, FRD | kg m^2 | p.vehicle.inertia_kg_m2
%     sym | g | gravity | m/s^2 | p.vehicle.gravity_m_s2
%   Doc: docs/project_home.m#plant_rigidBodyDerivative
    requireVector(x, [13 1], "x");
    requireVector(forceBody, [3 1], "forceBody");
    requireVector(torqueBody, [3 1], "torqueBody");
    [m, I, g] = validateRigidBodyParams(params);
    dx = rigidBodyDerivativeCore(x, forceBody, torqueBody, m, I, g);
end
