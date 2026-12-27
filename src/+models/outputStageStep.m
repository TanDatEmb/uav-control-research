function [actuator_motors, actuator_outputs, actuator_saturation] = outputStageStep(control, armed, p_alloc)
%OUTPUTSTAGESTEP Block output_stage: motor outputs and the saturation state of each motor (issue #318).
%   control is the allocated command before arming, so actuator_saturation shows a limit of the allocator, not the armed state.
    [actuator_motors, actuator_outputs] = alloc.motorOutput(control, armed, p_alloc);
    actuator_saturation = alloc.saturationState(control);
end
