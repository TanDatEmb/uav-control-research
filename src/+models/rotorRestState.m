function s = rotorRestState(p_rotor)
%ROTORRESTSTATE Start of the rotor state in the blocks esc and motor_electrical (issue #276).
%   These two read only what is the same for every flight: the ESC integrator (0) and the constant winding temperature. The shaft
%   speed and angle in s are not read there; motor_mechanical starts them from ic.rotor.
    s = propulsion.rotorArrayStepInit(p_rotor, 0);
end
