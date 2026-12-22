function x_next = rigidBodyStep(x, force_frd_n, torque_frd_nm, mass_properties, vehicle, contact, dt)
%RIGIDBODYSTEP One RK4 step of the rigid body with ground contact (model block rigid_body, ADR-0006 D76).
%   mass_properties holds the true mass and inertia (MassProperties bus, ADR-0006 D57), vehicle the nominal parameters.
%   The contact force is part of this step because every RK4 stage evaluates it.
    x_next = plant.rk4Step(x, force_frd_n, torque_frd_nm, dt, plant.withMassProperties(vehicle, mass_properties), contact);
end
