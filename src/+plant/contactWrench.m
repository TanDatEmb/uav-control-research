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
%   Home:
%     via | rigidBodyStep
%     order | 20
%     eq | d_i = z + (R\,\mathbf{r}_i)_3 - z_g
%     eq | v_i = v_z + \left(R\,(\vec{\omega} \times \mathbf{r}_i)\right)_3
%     eq | F_i = \max\left(0,\; k\,d_i + c\,s(d_i/d_0)\,v_i\right) \quad (d_i > 0), \qquad s(x) = 3x^2 - 2x^3
%     eq | \mathbf{F}_{t,i} = -\mu\,F_i\,\frac{\mathbf{v}_t}{\sqrt{\left\|\mathbf{v}_t\right\|^2 + v_s^2}}
%     text | The force is zero while a foot is above the ground ($d_i \le 0$), so the ground never pulls. The ramp $s$ rises from 0 to 1 over the first $d_0$ of penetration and stays at 1 beyond; it makes the force continuous at touch-down. The feet are spring-damper points at the positions $\mathbf{r}_i$ in the body frame.
%     sym | k | stiffness per foot | N/m | p.contact.stiffness_n_m
%     sym | c | damping per foot | N s/m | p.contact.damping_n_s_m
%     sym | d_0 | penetration over which damping ramps in | m | p.contact.damping_ramp_depth_m
%     sym | z_g | ground height, NED down positive | m | p.contact.ground_z_ned_m
%     sym | \mu | sliding friction coefficient | 1 | p.contact.friction_coefficient
%     sym | v_s | friction regularisation speed | m/s | p.contact.friction_regularization_speed_m_s
%     sym | \mathbf{r}_i | foot positions, FRD | m | p.contact.contact_pos_frd_m
%   Doc: docs/project_home.m#plant_contactWrench
    requireVector(x, [13 1], "x");
    if abs(norm(x(7:10)) - 1) > 1e-6
        error("plant:quaternion", "x(7:10) must be a unit quaternion (|q| within 1e-6 of 1).");
    end
    cp = validateContactParams(contact);
    [force, torque] = contactWrenchCore(x, cp);
end
