function entries = x500_corrected(overrides)
%X500_CORRECTED Allocator and thrust parameters made consistent with the x500 plant; the acceptance gates run on it.
%   Same fields as px4_v1_18_sitl, same plant. CA_ROTOR positions and moment ratio (PX4 v1.18.0 names) come
%   from config/vehicle/rigid_body_params.m, so a change there moves the plant and the allocator; its source is the SDF
%   geometry of PX4-gazebo-models bb0b9cf9. THR_MDL_FAC 0.67
%   is the fit of PX4's thrust model to the gz quadratic motor map (rms error 0.008 of the maximum thrust, D-7).
%   MPC_THR_HOVER 0.59: with THR_MDL_FAC 0.67 the exact normalised hover thrust is 0.5963, so the Z integrator carries 0.006
%   (D-5). PX4 names and units verbatim (D27); the rotor order is the PX4 order (ADR-0002 D18).
    if nargin < 1, overrides = struct(); end   % of rigid_body_params: arm length, thrust constant (#355)
    vehicle = rigid_body_params(overrides).rigid_body_params;   % the only place of the rotor positions (config/vehicle)
    at = vehicle.motor_pos_frd_m;   % m, FRD; the height is without effect while the thrust axes are upright (#359)
    k = vehicle.motor_spin_dir * vehicle.yaw_torque_per_thrust_m;   % moment ratio, + for CCW
    p = struct( ...
        "CA_ROTOR0_PX", at(1, 1), "CA_ROTOR0_PY", at(2, 1), "CA_ROTOR0_PZ", at(3, 1), "CA_ROTOR0_KM", k(1), ...
        "CA_ROTOR1_PX", at(1, 2), "CA_ROTOR1_PY", at(2, 2), "CA_ROTOR1_PZ", at(3, 2), "CA_ROTOR1_KM", k(2), ...
        "CA_ROTOR2_PX", at(1, 3), "CA_ROTOR2_PY", at(2, 3), "CA_ROTOR2_PZ", at(3, 3), "CA_ROTOR2_KM", k(3), ...
        "CA_ROTOR3_PX", at(1, 4), "CA_ROTOR3_PY", at(2, 4), "CA_ROTOR3_PZ", at(3, 4), "CA_ROTOR3_KM", k(4), ...
        "THR_MDL_FAC", 0.67, ...
        "MPC_THR_HOVER", 0.59);
    entries.x500_corrected = p;
end
