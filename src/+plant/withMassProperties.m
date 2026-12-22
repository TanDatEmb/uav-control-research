function vehicle = withMassProperties(vehicle, mass_properties)
%WITHMASSPROPERTIES Rigid-body parameters with the mass and inertia of a MassProperties bus (ADR-0006 D57).
%   vehicle = plant.withMassProperties(vehicle, mass_properties) returns the rigid_body_params struct with mass_kg (kg) and
%   inertia_kg_m2 (kg m^2, FRD about the centre of gravity) taken from the bus; the other fields stay. The L0 rigid body
%   has its centre of gravity at the body origin (ADR-0005 D32), so cg_frd_m must be zero.
%   Error id: plant:massProperties.
    if any(mass_properties.cg_frd_m ~= 0)
        error("plant:massProperties", "cg_frd_m must be zero: the rigid body has its centre of gravity at the origin.");
    end
    vehicle.mass_kg = mass_properties.mass_kg;
    vehicle.inertia_kg_m2 = mass_properties.inertia_kg_m2;
end
