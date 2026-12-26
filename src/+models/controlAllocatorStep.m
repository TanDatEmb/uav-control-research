function [control, torque_setpoint_achieved, sat_pos, sat_neg, unallocated_torque] = controlAllocatorStep(torque_sp, thrust_sp, ...
    M, p_alloc)
%CONTROLALLOCATORSTEP Block control_allocator: alloc.allocate and the saturation flags for the rate controller.
    [control, status] = alloc.allocate(torque_sp, thrust_sp, M, p_alloc);
    torque_setpoint_achieved = status.torque_setpoint_achieved;
    unallocated_torque = status.unallocated_torque;
    [sat_pos, sat_neg] = ctrl.saturationFlags(status.unallocated_torque, status.torque_setpoint_achieved);
end
