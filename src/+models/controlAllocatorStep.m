function [control, torque_setpoint_achieved, sat_pos, sat_neg, unallocated_torque, unallocated_thrust] = controlAllocatorStep(torque_sp, thrust_sp, ...
    M, p_alloc)
%CONTROLALLOCATORSTEP Block control_allocator: allocation at the airmode of p_alloc and the saturation flags for the rate controller.
%   p_alloc.level.airmode disabled runs alloc.allocate, the others alloc.allocateAirmode.
    if p_alloc.level.airmode == alloc.Airmode.disabled
        [control, status] = alloc.allocate(torque_sp, thrust_sp, M, p_alloc);
    else
        [control, status] = alloc.allocateAirmode(torque_sp, thrust_sp, M, p_alloc, p_alloc.level.airmode);
    end
    torque_setpoint_achieved = status.torque_setpoint_achieved;
    unallocated_torque = status.unallocated_torque;
    unallocated_thrust = status.unallocated_thrust;   % read by the hover thrust estimator
    [sat_pos, sat_neg] = ctrl.saturationFlags(status.unallocated_torque, status.torque_setpoint_achieved);
end
