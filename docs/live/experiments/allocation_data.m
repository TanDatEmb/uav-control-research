function p = allocation_data(p, value)
%ALLOCATION_DATA The form of docs/live/math_allocation.m: geometry and motors of one vehicle, for any vehicle (issue #321).
%   p = allocation_data(project, lx=..., ly=..., ...) takes the parameters of the project (home_setup) and puts the given values in
%   their place; [] keeps the value of the project. The files of config/ do not change.
%   lx ly kappa m, kF N s^2/rad^2, omegamin omegamax rad/s, f 1, m kg.
    arguments
        p (1, 1) struct
        value.lx double {mustBeScalarOrEmpty, mustBePositive} = []
        value.ly double {mustBeScalarOrEmpty, mustBePositive} = []
        value.kappa double {mustBeScalarOrEmpty, mustBePositive} = []
        value.kF double {mustBeScalarOrEmpty, mustBePositive} = []
        value.omegamin double {mustBeScalarOrEmpty, mustBeNonnegative} = []
        value.omegamax double {mustBeScalarOrEmpty, mustBePositive} = []
        value.f double {mustBeScalarOrEmpty, mustBeInRange(value.f, 0, 1)} = []
        value.m double {mustBeScalarOrEmpty, mustBePositive} = []
    end
    a = p.alloc;
    names = "CA_ROTOR" + (0:3) + "_";
    size_ = struct("PX", value.lx, "PY", value.ly, "KM", value.kappa);
    for field = ["PX" "PY" "KM"]
        old = arrayfun(@(name) a.(name + field), names);
        new = pick(size_.(field), mean(abs(old)));
        for n = 1:4
            a.(names(n) + field) = sign(old(n)) * new;
        end
    end
    a.THR_MDL_FAC = pick(value.f, a.THR_MDL_FAC);
    a.SIM_GZ_EC_MIN = pick(value.omegamin, a.SIM_GZ_EC_MIN);
    a.SIM_GZ_EC_MAX = pick(value.omegamax, a.SIM_GZ_EC_MAX);
    if a.SIM_GZ_EC_MIN >= a.SIM_GZ_EC_MAX
        error("allocation_data:speeds", "The lowest speed command must be below the highest.")
    end
    arms = abs([a.CA_ROTOR0_PX, a.CA_ROTOR0_PY]);
    if min(arms) / (sqrt(2) * max(arms)) < 0.2   % alloc.allocate skips motors with a smaller mixer entry when it desaturates
        error("allocation_data:arms", "One arm is %.3g times the other; the results (7) and (8) hold up to 3.5 times.", max(arms) / min(arms))
    end
    p.alloc = a;
    p.M = alloc.mixMatrix(alloc.effectivenessMatrix(a));
    p.propulsion.motor_thrust_coeff_n_s2 = pick(value.kF, p.propulsion.motor_thrust_coeff_n_s2);
    p.mass_properties.mass_kg = pick(value.m, p.mass_properties.mass_kg);
end

function value = pick(value, default)
    if isempty(value), value = default; end
end
