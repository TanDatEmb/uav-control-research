function [force, torque] = contactWrench(x, contact)
%CONTACTWRENCH Ground-contact force and torque on the body from spring-damper feet (issue #18).
%   [force, torque] = plant.contactWrench(x, contact) returns the total force [3x1, N, FRD] and torque
%   about the centre of mass [3x1, N m, FRD] for state x = [pos_ned_m(3); vel_ned_m_s(3); q_wb(4);
%   rates_rad_s(3)] and contact parameters (config/vehicle/ground_contact_params.m).
%   Foot i sits at r_i (FRD). Its height is z_i = z + (R r_i)(3) and its down speed
%   v_i = vz + (R (w x r_i))(3). With penetration d_i = z_i - ground_z_ned_m the up force is
%       0                                  if d_i <= 0
%       max(0, k d_i + c s(d_i/d0) v_i)    if d_i > 0,   s(x) = 3x^2 - 2x^3 on [0, 1] (1 beyond)
%   The ramp s makes the force continuous at touch-down; max(0, .) means the ground never pulls.
%   Optional sliding friction (friction_coefficient mu and friction_regularization_speed_m_s vs, both or
%   neither): per foot in contact a horizontal force -mu Fn vt/sqrt(|vt|^2 + vs^2) in the world, vt the horizontal
%   foot velocity (centre velocity plus rotation). Smooth regularised Coulomb: no stiction.
%   Without the friction fields the ground is frictionless. q_wb must be a unit quaternion (|q| within 1e-6 of 1).
%   Error ids: plant:type, plant:size, plant:nonfinite, plant:quaternion, plant:contact.
%   Doc: docs/live/math_body.m#contact
    requireVector(x, [13 1], "x");
    if abs(norm(x(7:10)) - 1) > 1e-6
        error("plant:quaternion", "x(7:10) must be a unit quaternion (|q| within 1e-6 of 1).");
    end
    cp = validateContactParams(contact);
    [force, torque] = contactWrenchCore(x, cp);
end
