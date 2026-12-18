function dx = rigidBodyDerivativeCore(x, forceBody, torqueBody, m, I, g)
%RIGIDBODYDERIVATIVECORE Unvalidated 6-DOF rigid-body state derivative (internal helper).
%   dx = rigidBodyDerivativeCore(x, forceBody, torqueBody, m, I, g) evaluates the continuous-time
%   derivative for x = [pos_ned_m(3); vel_ned_m_s(3); q_wb(4); rates_rad_s(3)], body force
%   forceBody [N, FRD], body torque torqueBody [N m, FRD], mass m [kg], inertia I [kg m^2, FRD],
%   and gravity g [m/s^2, NED +z]. Does not validate inputs or normalise q_wb.
    vel = x(4:6);
    q = x(7:10);
    w = x(11:13);

    dpos = vel;
    dvel = [0; 0; g] + frames.rotateBodyToWorld(q, forceBody) / m;
    dq = frames.quatDerivative(q, w);
    dw = I \ (torqueBody - cross(w, I * w));

    dx = [dpos; dvel; dq; dw];
end
