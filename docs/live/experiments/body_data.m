function p = body_data(p, value)
%BODY_DATA The form of docs/live/math_body.m: parameters of one vehicle, for any vehicle (issue #321).
%   p = body_data(project, m=..., Ixx=..., ...) takes the parameters of the project (home_setup) and puts the given values in their
%   place; [] keeps the value of the project. The files of config/ do not change.
%   m kg, Ixx Iyy Izz kg m^2, g m/s^2, k N/m and c N s/m of one foot, mu 1.
    arguments
        p (1, 1) struct
        value.m double {mustBeScalarOrEmpty, mustBePositive} = []
        value.Ixx double {mustBeScalarOrEmpty, mustBePositive} = []
        value.Iyy double {mustBeScalarOrEmpty, mustBePositive} = []
        value.Izz double {mustBeScalarOrEmpty, mustBePositive} = []
        value.g double {mustBeScalarOrEmpty, mustBePositive} = []
        value.k double {mustBeScalarOrEmpty, mustBePositive} = []
        value.c double {mustBeScalarOrEmpty, mustBeNonnegative} = []
        value.mu double {mustBeScalarOrEmpty, mustBeNonnegative} = []
    end
    p.mass_properties.mass_kg = pick(value.m, p.mass_properties.mass_kg);
    inertia = p.mass_properties.inertia_kg_m2;
    inertia(1, 1) = pick(value.Ixx, inertia(1, 1));
    inertia(2, 2) = pick(value.Iyy, inertia(2, 2));
    inertia(3, 3) = pick(value.Izz, inertia(3, 3));
    p.mass_properties.inertia_kg_m2 = inertia;
    p.vehicle.gravity_m_s2 = pick(value.g, p.vehicle.gravity_m_s2);
    p.contact.stiffness_n_m = pick(value.k, p.contact.stiffness_n_m);
    p.contact.damping_n_s_m = pick(value.c, p.contact.damping_n_s_m);
    p.contact.friction_coefficient = pick(value.mu, p.contact.friction_coefficient);
    p.vehicle = plant.withMassProperties(p.vehicle, p.mass_properties);
    principal = sort(eig(inertia));
    if principal(1) <= 0 || principal(3) > principal(1) + principal(2)
        error("body_data:inertia", "No rigid body has these moments of inertia: each must be at most the sum of the other two.")
    end
end

function value = pick(value, default)
    if isempty(value), value = default; end
end
