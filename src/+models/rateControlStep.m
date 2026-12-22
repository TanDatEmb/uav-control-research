function [torque_sp, thrust_sp, rate_landed, s] = rateControlStep(vehicle_angular_velocity, rates_sp, ...
    vehicle_attitude_setpoint, armed, vehicle_land_detected, sat_pos, sat_neg, s, p, k)
%RATECONTROLSTEP Block mc_rate_control: ctrl.rateControl with its landed and disarmed logic.
%   Disarmed resets the integrator; disarmed, maybe landed or landed holds it. The thrust setpoint passes through.
    if ~armed
        s = ctrl.rateControlResetIntegral(s);
    end
    rate_landed = vehicle_land_detected.maybe_landed || vehicle_land_detected.landed;
    [torque_sp, s] = ctrl.rateControl(rates_sp, vehicle_angular_velocity.xyz, vehicle_angular_velocity.xyz_derivative, ...
        ~armed || rate_landed, sat_pos, sat_neg, s, k.gains, p.dt1);
    thrust_sp = vehicle_attitude_setpoint.thrust_body;
end
