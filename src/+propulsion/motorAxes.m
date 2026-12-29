function [axis_frd, declared_axis_frd] = motorAxes(position_frd_m, spin_dir, motor_tilt_deg, motor_tilt_error_deg)
%MOTORAXES Unit thrust axis of every rotor from its tilt angle (issue #359).
%   [axis_frd, declared_axis_frd] = propulsion.motorAxes(position_frd_m, spin_dir, motor_tilt_deg, motor_tilt_error_deg)
%     position_frd_m        3xN m, hub positions from the body origin
%     spin_dir              1xN, +1 counter-clockwise, -1 clockwise seen from above
%     motor_tilt_deg        scalar (all rotors) or 1xN deg, 0 to 5: the angle the controller knows
%     motor_tilt_error_deg  optional, scalar or 1xN deg, default 0, -5 to 5: mounting error, unknown to the controller
%   axis_frd           3xN, axis of the plant (p_rotor.axis_frd): tilt plus error
%   declared_axis_frd  3xN, axis of the allocator (CA_ROTORn_AX, _AY, _AZ, see alloc.withRotorAxes): the tilt alone
%   The thrust leans square to the arm, to the side on which its torque adds to the reaction torque of the propeller. With
%   the spin s, the hub (x, y), r = sqrt(x^2 + y^2) and the angle d: axis = (-s sin(d) y / r, s sin(d) x / r, -cos(d)).
%   0 deg gives exactly [0; 0; -1].
%   Error id: propulsion:params.
%   Doc: docs/live/math_allocation.m#motor_tilt
    if nargin < 4, motor_tilt_error_deg = 0; end
    n = size(position_frd_m, 2);
    if ~isa(position_frd_m, "double") || ~isreal(position_frd_m) || ~isequal(size(position_frd_m), [3 n]) || n < 1 ...
            || ~all(isfinite(position_frd_m), "all")
        error("propulsion:params", "position_frd_m must be a finite real 3xN double.");
    end
    if ~isa(spin_dir, "double") || ~isreal(spin_dir) || ~isequal(size(spin_dir), [1 n]) || ~all(abs(spin_dir) == 1)
        error("propulsion:params", "spin_dir must be 1xN with entries +1 or -1.");
    end
    tilt = perRotor(motor_tilt_deg, n, "motor_tilt_deg");
    if any(tilt < 0 | tilt > 5)
        error("propulsion:params", "motor_tilt_deg must lie between 0 and 5 deg.");
    end
    tiltError = perRotor(motor_tilt_error_deg, n, "motor_tilt_error_deg");
    if any(abs(tiltError) > 5)
        error("propulsion:params", "motor_tilt_error_deg must lie between -5 and 5 deg.");
    end
    arm = sqrt(position_frd_m(1, :) .^ 2 + position_frd_m(2, :) .^ 2);
    if any(arm <= 0)
        error("propulsion:params", "A rotor above the body origin has no tilt direction.");
    end
    declared_axis_frd = leaningAxes(position_frd_m, spin_dir, arm, tilt);
    axis_frd = leaningAxes(position_frd_m, spin_dir, arm, tilt + tiltError);
end

function a = leaningAxes(position, spin, arm, angle_deg)
    angle = frames.degToRad(angle_deg);
    lean = spin .* sin(angle) ./ arm;
    a = [-lean .* position(2, :); lean .* position(1, :); -cos(angle)] + 0;   % + 0 turns -0 into 0
end

function v = perRotor(value, n, name)
    if ~isa(value, "double") || ~isreal(value) || ~(isscalar(value) || isequal(size(value), [1 n])) || ~all(isfinite(value))
        error("propulsion:params", "%s must be finite, one angle or 1x%d.", name, n);
    end
    v = value .* ones(1, n);
end
