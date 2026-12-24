function [actuator_motors, actuator_outputs] = motorOutput(control, armed, p, timestamp_us)
%MOTOROUTPUT Output stage: normalised motor thrust to the gz ESC rotor speed in rad/s (ICD rev 2 F1).
%   [actuator_motors, actuator_outputs] = alloc.motorOutput(control, armed, p [, timestamp_us])
%     control   4x1 in [0, 1] from alloc.allocate (a NaN entry is a stopped motor)
%     armed     logical scalar
%     p         THR_MDL_FAC, SIM_GZ_EC_MIN, SIM_GZ_EC_MAX, SIM_GZ_EC_DIS (PX4 names and units)
%     timestamp_us  optional uint64, written to the timestamps (default 0: the caller sets them)
%   actuator_motors   ActuatorMotors bus struct: control 12x1 = control in slots 1 to 4, NaN elsewhere, and NaN in all
%                     slots when disarmed (CA_ROTOR_COUNT = 4)
%   actuator_outputs  ActuatorOutputs bus struct: noutputs = 4, output 16x1 in rad/s: slots 1 to 4 as below, zero beyond.
%   Chain as in PX4 (FunctionMotors::updateValues, then the mixer module output range): with f = THR_MDL_FAC in
%   (0, 1], x solves f x^2 + (1 - f) x = control, x = -b/(2f) + sqrt(b^2/(4 f^2) + control/f) with b = 1 - f, x = control
%   for f = 0 or control <= FLT_EPSILON (as FunctionMotors); output = SIM_GZ_EC_MIN + x (SIM_GZ_EC_MAX - SIM_GZ_EC_MIN). A disarmed or NaN motor gives
%   SIM_GZ_EC_DIS (0). Error ids: alloc:input, alloc:params.
%   Home:
%     order | 70
%     eq | f\,x^2 + (1 - f)\,x = u
%     eq | x = -\frac{b}{2f} + \sqrt{\frac{b^2}{4f^2} + \frac{u}{f}}, \qquad b = 1 - f
%     eq | \omega_{cmd} = \omega_{min} + x\,\left(\omega_{max} - \omega_{min}\right)
%     text | The inverse of the PX4 thrust model turns the normalised motor thrust $u$ into the normalised command $x$, which is scaled to the rotor speed range of the simulated ESC. A disarmed or stopped motor gets the disarmed value.
%     sym | f | thrust model factor (THR_MDL_FAC) | 1 | p.alloc.THR_MDL_FAC
%     sym | \omega_{min} | lowest command (SIM_GZ_EC_MIN) | rad/s | p.alloc.SIM_GZ_EC_MIN
%     sym | \omega_{max} | highest command (SIM_GZ_EC_MAX) | rad/s | p.alloc.SIM_GZ_EC_MAX
%     try | [~, out] = alloc.motorOutput(0.5 * ones(4, 1), true, p.alloc); out.output(1:4)'
%   Doc: docs/project_home.m#alloc_motorOutput
    if ~isa(control, "double") || ~isreal(control) || ~isequal(size(control), [4 1]) || any(isinf(control)) ...
            || any(control < 0) || any(control > 1)   % comparisons with NaN are false: NaN passes
        error("alloc:input", "control must be a real 4x1 double in [0, 1] (NaN = stopped motor).");
    end
    if ~islogical(armed) || ~isscalar(armed)
        error("alloc:input", "armed must be a logical scalar.");
    end
    checkParams(p);
    if nargin >= 4
        if ~isa(timestamp_us, "uint64") || ~isscalar(timestamp_us)
            error("alloc:input", "timestamp_us must be a uint64 scalar.");
        end
        ts = timestamp_us;
    else
        ts = uint64(0);
    end

    f = p.THR_MDL_FAC;
    x = control;
    if f > double(eps("single"))   % FLT_EPSILON as in FunctionMotors: below it the model is linear
        b = 1 - f;
        t1 = b / (2 * f);
        t2 = b * b / (4 * f * f);
        for i = 1:4
            if x(i) > double(eps("single"))
                x(i) = -t1 + sqrt(t2 + x(i) / f);
            end
        end
    end
    motors = NaN(12, 1);
    outputs = zeros(16, 1);
    for i = 1:4
        if armed && ~isnan(x(i))
            motors(i) = control(i);
            outputs(i) = p.SIM_GZ_EC_MIN + x(i) * (p.SIM_GZ_EC_MAX - p.SIM_GZ_EC_MIN);
        else
            outputs(i) = p.SIM_GZ_EC_DIS;
        end
    end
    actuator_motors = struct("timestamp", ts, "timestamp_sample", ts, "reversible_flags", uint16(0), "control", motors);
    actuator_outputs = struct("timestamp", ts, "noutputs", uint32(4), "output", outputs);
end

function checkParams(p)
    if ~isstruct(p) || ~isscalar(p) || ~isfield(p, "THR_MDL_FAC") || ~isfield(p, "SIM_GZ_EC_MIN") ...
            || ~isfield(p, "SIM_GZ_EC_MAX") || ~isfield(p, "SIM_GZ_EC_DIS")
        error("alloc:params", "p needs THR_MDL_FAC, SIM_GZ_EC_MIN, SIM_GZ_EC_MAX, SIM_GZ_EC_DIS.");
    end
    checkScalar(p.THR_MDL_FAC);
    checkScalar(p.SIM_GZ_EC_MIN);
    checkScalar(p.SIM_GZ_EC_MAX);
    checkScalar(p.SIM_GZ_EC_DIS);
    if p.THR_MDL_FAC < 0 || p.THR_MDL_FAC > 1 || p.SIM_GZ_EC_MIN < 0 || p.SIM_GZ_EC_MAX <= p.SIM_GZ_EC_MIN || p.SIM_GZ_EC_DIS < 0
        error("alloc:params", "THR_MDL_FAC in [0, 1], 0 <= SIM_GZ_EC_MIN < SIM_GZ_EC_MAX, SIM_GZ_EC_DIS >= 0.");
    end
end

function checkScalar(x)
    if ~isa(x, "double") || ~isscalar(x) || ~isreal(x) || ~isfinite(x)
        error("alloc:params", "THR_MDL_FAC, SIM_GZ_EC_MIN, SIM_GZ_EC_MAX and SIM_GZ_EC_DIS must be finite real double scalars.");
    end
end
