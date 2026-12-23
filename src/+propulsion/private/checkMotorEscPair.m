function checkMotorEscPair(level)
%CHECKMOTORESCPAIR Motor and ESC levels that work together: gzLag with passThrough, dcMotor with governor.
%   Only the callers that run all stages check this (propulsion.rotorArrayStep, propulsion.rotorStep): in the model an inactive
%   Variant choice sees the level of the other part that is in p. Error id: propulsion:params.
    if ~isstruct(level) || ~isscalar(level) || ~isfield(level, "motor") || ~isfield(level, "esc")
        error("propulsion:params", "p_propulsion.level needs motor and esc.");
    end
    if (level.motor ~= propulsion.MotorModel.gzLag) ~= (level.esc ~= propulsion.EscModel.passThrough)
        error("propulsion:params", "Motor dcMotor needs ESC governor, motor gzLag needs ESC passThrough.");
    end
end
