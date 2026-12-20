function s = rateControlResetIntegral(s)
%RATECONTROLRESETINTEGRAL Zero the integrator of ctrl.rateControl (PX4 v1.18.0 RateControl::resetIntegral).
%   s = ctrl.rateControlResetIntegral(s) with s the state from ctrl.rateControlInit sets rate_int to zeros(3, 1) and keeps
%   every other field: PX4 calls it while disarmed and never resets the yaw torque filter.
    s.rate_int = zeros(3, 1);
end
