function p = effectiveParams(profile)
%EFFECTIVEPARAMS All UPPER_CASE (PX4) parameters of the config for one profile, merged into one struct.
%   Test support: px4_default_gains, hover_thrust_params, allocation_params, motor_params and the named profile. A name defined twice is
%   an error, so the profile cannot silently override a base value.
    parts = {px4_default_gains().px4_default_gains, hover_thrust_params().hover_thrust_params, allocation_params().allocation_params, ...
        motor_params().motor_params, feval(profile).(profile)};
    p = struct();
    for k = 1:numel(parts)
        for name = reshape(string(fieldnames(parts{k})), 1, [])
            if isempty(regexp(name, "^[A-Z][A-Z0-9_]*$", "once"))
                continue
            end
            assert(~isfield(p, name), "px4test:duplicate", "%s is defined twice", name);
            p.(name) = parts{k}.(name);
        end
    end
end
