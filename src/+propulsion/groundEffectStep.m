function rotor_thrust_n = groundEffectStep(propeller_thrust_n, env, p_rotor, p_propulsion)
%GROUNDEFFECTSTEP Thrust of every rotor with the ground effect (model block ground_effect, issue #154).
%   rotor_thrust_n = propulsion.groundEffectStep(propeller_thrust_n, env, p_rotor, p_propulsion)
%     propeller_thrust_n  12x1 N from propulsion.propellerStep, NaN after rotor N = numel(p_rotor)
%     env                 RotorEnvironment bus; height_agl_m and down_axis_frd are read when the switch is on
%   p_propulsion.ground_effect false: the input, unchanged. True: times propulsion.groundEffectFactor at each hub, with
%   the radius of p_propulsion.blade, at every propeller level. The torque does not change
%   (an approximation, see propulsion.groundEffectFactor).
%   Error ids: propulsion:input, propulsion:params.
    rotor_thrust_n = propeller_thrust_n;
    if ~p_propulsion.ground_effect
        return
    end
    checkInputs(env, p_rotor, p_propulsion);
    for i = 1:numel(p_rotor)
        rotor_thrust_n(i) = propulsion.groundEffectFactor(env.height_agl_m, env.down_axis_frd, p_rotor(i).position_frd_m, ...
            p_propulsion.blade.radius_m) * propeller_thrust_n(i);
    end
end

function checkInputs(env, p_rotor, pp)
    if ~isfield(pp, "blade") || ~isstruct(pp.blade) || ~isscalar(pp.blade) || ~isfield(pp.blade, "radius_m") ...
            || ~finiteScalar(pp.blade.radius_m) || pp.blade.radius_m <= 0
        error("propulsion:params", "ground_effect needs blade.radius_m, a finite real double scalar > 0.");
    end
    for i = 1:numel(p_rotor)
        if ~finiteVector(p_rotor(i).position_frd_m)
            error("propulsion:params", "p_rotor(%d): position_frd_m must be finite 3x1.", i);
        end
    end
    if ~finiteScalar(env.height_agl_m) || ~finiteVector(env.down_axis_frd)
        error("propulsion:input", "env.height_agl_m must be a finite real double scalar, env.down_axis_frd finite 3x1.");
    end
end

function ok = finiteVector(x)
    ok = isa(x, "double") && isreal(x) && isequal(size(x), [3 1]) && all(isfinite(x));
end

function ok = finiteScalar(x)
    ok = isa(x, "double") && isscalar(x) && isreal(x) && isfinite(x);
end
