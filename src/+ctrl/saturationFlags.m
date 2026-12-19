function [sat_pos, sat_neg] = saturationFlags(unallocated_torque, torque_setpoint_achieved)
%SATURATIONFLAGS Rate controller saturation flags from the control allocator status.
%   [sat_pos, sat_neg] = ctrl.saturationFlags(unallocated_torque, torque_setpoint_achieved)
%   Mirrors MulticopterRateControl::Run (PX4 v1.18.0): unless the torque setpoint was achieved, an axis is
%   saturated positive when its unallocated torque exceeds FLT_EPSILON and negative when it is below -FLT_EPSILON.
%   unallocated_torque 3x1 normalised (control_allocator_status), torque_setpoint_achieved logical scalar.
%   Error id: ctrl:input.
    if ~isa(unallocated_torque, "double") || ~isreal(unallocated_torque) || ~isequal(size(unallocated_torque), [3 1]) ...
            || ~all(isfinite(unallocated_torque))
        error("ctrl:input", "unallocated_torque must be a finite real 3x1 double.");
    end
    if ~islogical(torque_setpoint_achieved) || ~isscalar(torque_setpoint_achieved)
        error("ctrl:input", "torque_setpoint_achieved must be a logical scalar.");
    end
    if torque_setpoint_achieved
        sat_pos = false(3, 1);
        sat_neg = false(3, 1);
    else
        sat_pos = unallocated_torque > double(eps("single"));
        sat_neg = unallocated_torque < -double(eps("single"));
    end
end
