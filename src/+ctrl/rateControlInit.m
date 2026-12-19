function s = rateControlInit(p)
%RATECONTROLINIT Initial state of ctrl.rateControl: integrator and yaw torque filter at zero.
%   s = ctrl.rateControlInit(p) with p the parameter struct of ctrl.rateControl (checked here and in rateControl).
%   State: rate_int (3x1, normalised torque, PX4 _rate_int) and yaw_torque_filtered (1x1, AlphaFilter state, starts at
%   0 as in PX4 where the filter is never reset). A fixed-field struct, no persistent variable (spec D8).
%   Error id: ctrl:params.
    rateParams(p);
    s = struct("rate_int", zeros(3, 1), "yaw_torque_filtered", 0);
end
