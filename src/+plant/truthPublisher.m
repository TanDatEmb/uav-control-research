function [local_position, attitude, angular_velocity, in_contact] = truthPublisher(x, force_frd_n, torque_frd_nm, ...
    mass_properties, vehicle, contact, t)
%TRUTHPUBLISHER The three groundtruth topics and the contact flag from the plant state (model block truth_publisher).
%   x is the state at the start of the tick; force_frd_n and torque_frd_nm are the wrench of the latest G0 step without
%   ground contact. Outputs: VehicleLocalPosition, VehicleAttitude, VehicleAngularVelocity, logical (ADR-0006 D47).
    [contactForce, contactTorque] = plant.contactWrench(x, contact);
    in_contact = any(contactForce);
    dx = plant.rigidBodyDerivative(x, force_frd_n + contactForce, torque_frd_nm + contactTorque, ...
        plant.withMassProperties(vehicle, mass_properties));
    [local_position, attitude, angular_velocity] = plant.truthBuses(plant.truthTopics(x, dx, t));
end
