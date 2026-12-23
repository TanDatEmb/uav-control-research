function [A, B, trim] = linearize_hover(cfg)
%LINEARIZE_HOVER Continuous-time A, B of the plant at the hover trim, without toolboxes (issue #103).
%   [A, B, trim] = linearize_hover(cfg) linearizes dx/dt = f(x, u) at trim = trim_hover(cfg) (cfg: see trim_hover).
%     x  (13 + N)x1: pos_ned_m (3, m), vel_ned_m_s (3, m/s), q_wb (4, Hamilton wxyz, body FRD to NED), rates_rad_s
%        (3, FRD rad/s), speeds of the N used rotors (rad/s)
%     u  Nx1: actuator_outputs.output of the used rotors, rad/s
%   A is (13 + N)x(13 + N), B is (13 + N)xN. The outputs are deviations from trim.x and trim.rotor_speed_rad_s.
%   The four quaternion components are independent states here, as in the plant: q_w does not move to first order, and
%   small roll, pitch and yaw angles are 2 q_x, 2 q_y, 2 q_z.
%   Method: central differences over trim.rigid_body_derivative and propulsion.rotorArrayStep. Step 1e-3 max(1, |value|)
%   per state and input: rigid body and L0 wrench are quadratic in every variable, for which a central difference has no
%   truncation error, so the step only has to be large against rounding (about 1e-12 relative here).
%   Rotor lag: propulsion.rotorStep is a discrete step, so d(speed)/dt = (speed after dt - speed) / dt, extrapolated to
%   dt = 0 from dt = 1e-3 and 0.5e-3 of the smallest time constant (Richardson, relative error (dt/tau)^2 / 12 < 1e-7).
%   The lag has two time constants (up and down) and the trim sits on the switch: the slope is 1/time_constant_up_s
%   for a rising and 1/time_constant_down_s for a falling command. The central difference returns their mean
%   (60 1/s for 80 and 40 1/s). A design that must hold for both should also check the two one-sided values.
%   Motor dcMotor with ESC governor is not linearized: trim_hover sets both to L0. Its small-signal time constant at hover
%   is time_constant_up_s in both directions, plus the slow integrator.
%   With rotor_body momentum the torque of the rotor acceleration, -spin_dir J_r d(speed)/dt axis, is added to the rates: the
%   trim wrench has none, because its rotor step keeps the speed. It enters both A (rotor speeds) and B.
%   The gyroscopic part is in the trim wrench: it enters A (rates) when the rotors have a net momentum at hover.
%   The switch imbalance is taken as false, as in trim_hover.
%   A rotor held off (omega_max_scale 0) has zero rows and columns.
%   Error ids: trim:config, trim:noSolution.
    trim = trim_hover(cfg);
    n = numel(trim.rotor_speed_rad_s);
    x0 = [trim.x; trim.rotor_speed_rad_s];
    u0 = trim.rotor_speed_rad_s;
    f = @(x, u) derivative(x, u, trim);
    turning = u0 > 0;
    A = centralDifference(@(x) f(x, u0), x0, 13 + n, [true(13, 1); turning]);
    B = centralDifference(@(u) f(x0, u), u0, 13 + n, turning);
end

function dx = derivative(x, u, trim)
    domega = rotorAcceleration(x, u, trim);
    dx = [trim.rigid_body_derivative(x(1:13), x(14:end)); domega];
    pp = trim.p.propulsion;
    if pp.level.rotor_body == propulsion.RotorBodyModel.momentum
        torque = zeros(3, 1);
        for i = 1:numel(u)
            torque = torque - trim.p.rotor(i).spin_dir * pp.motor.rotor_inertia_kg_m2 * domega(i) * trim.p.rotor(i).axis_frd;
        end
        dx(11:13) = dx(11:13) + trim.p.vehicle.inertia_kg_m2 \ torque;
    end
end

function J = centralDifference(f, z0, nOut, active)
    J = zeros(nOut, numel(z0));
    for k = find(active)'
        h = 1e-3 * max(1, abs(z0(k)));
        zp = z0;
        zm = z0;
        zp(k) = z0(k) + h;
        zm(k) = z0(k) - h;
        J(:, k) = (f(zp) - f(zm)) / (zp(k) - zm(k));
    end
end

function domega = rotorAcceleration(x, u, trim)
    omega = x(14:end);
    env = trim.environment(x(1:13));
    pp = trim.p.propulsion;
    tau = min(pp.time_constant_up_s, pp.time_constant_down_s) * min([trim.p.rotor.time_constant_scale]);
    dt = 1e-3 * tau;
    domega = 2 * slope(0.5 * dt) - slope(dt);

    function d = slope(h)
        ref = NaN(16, 1);
        ref(1:numel(u)) = u;
        s = propulsion.rotorArrayStepInit(trim.p.rotor, omega);
        [~, telemetry] = propulsion.rotorArrayStep(ref, s, env, trim.power, trim.p.rotor, trim.p.propulsion, h);
        d = (telemetry.rotor_speed_rad_s(1:numel(u)) - omega) / h;
    end
end
