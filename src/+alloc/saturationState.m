function actuator_saturation = saturationState(control, timestamp_us)
%SATURATIONSTATE Which motor commands are at a limit (PX4 control_allocator_status.actuator_saturation).
%   actuator_saturation = alloc.saturationState(control [, timestamp_us])
%     control       4x1 from alloc.allocate or alloc.allocateAirmode, limits 0 and 1; NaN (a stopped motor) gives 0
%     timestamp_us  optional uint64 (default 0: the caller sets it)
%   Returns the ActuatorSaturation bus struct: timestamp, actuator_saturation (int8 16x1): 2 = at the maximum, -2 = at the
%   minimum, 0 = neither, as in ControlAllocator::publish_control_allocator_status (v1.18.0) with its margin FLT_EPSILON.
%   Unused slots are 0 (PX4 gives 2 there, because their limits are both 0). The value describes the command, not the motor:
%   a motor can be at its current limit while the command is inside the range.
%   Error id: alloc:input.
    if ~isa(control, "double") || ~isreal(control) || ~isequal(size(control), [4 1]) || any(isinf(control))
        error("alloc:input", "control must be a real 4x1 double without Inf.");
    end
    if nargin >= 2
        if ~isa(timestamp_us, "uint64") || ~isscalar(timestamp_us)
            error("alloc:input", "timestamp_us must be a uint64 scalar.");
        end
        ts = timestamp_us;
    else
        ts = uint64(0);
    end
    margin = double(eps("single"));   % FLT_EPSILON
    state = zeros(16, 1, "int8");
    for i = 1:4
        if control(i) > 1 - margin
            state(i) = int8(2);
        elseif control(i) < margin
            state(i) = int8(-2);
        end
    end
    actuator_saturation = struct("timestamp", ts, "actuator_saturation", state);
end
