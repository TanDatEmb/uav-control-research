function s = attitudeControlInit(p)
%ATTITUDECONTROLINIT Initial state of ctrl.attitudeControl: the reference model is not yet initialised (first setpoint snaps).
%   s = ctrl.attitudeControlInit(p) with p the parameter struct of ctrl.attitudeControl (checked here and in
%   attitudeControl). State: q_ref (4x1, reference attitude [w x y z], PX4 _q_ref), omega_correction and omega_command
%   (3x1, rad/s, in the reference body frame), ref_initialized (logical). Fixed-field struct, no persistent variable (spec D8).
%   Error id: ctrl:params.
    attitudeParams(p);
    s = struct("q_ref", [1; 0; 0; 0], "omega_correction", zeros(3, 1), "omega_command", zeros(3, 1), "ref_initialized", false);
end
