function [control, torque_setpoint_achieved, unallocated_torque, sat_pos, sat_neg] = controlAllocatorStep(torque_sp, thrust_sp, p)
%CONTROLALLOCATORSTEP Block control_allocator: allocation at the airmode of p and the saturation flags for the rate controller.
%   p.alloc.level.airmode disabled runs alloc.allocate, the others alloc.allocateAirmode.
    if p.alloc.level.airmode == alloc.Airmode.disabled
        [control, status] = alloc.allocate(torque_sp, thrust_sp, p.M, p.alloc);
    else
        [control, status] = alloc.allocateAirmode(torque_sp, thrust_sp, p.M, p.alloc, p.alloc.level.airmode);
    end
    torque_setpoint_achieved = status.torque_setpoint_achieved;
    unallocated_torque = status.unallocated_torque;
    [sat_pos, sat_neg] = ctrl.saturationFlags(status.unallocated_torque, status.torque_setpoint_achieved);
end
