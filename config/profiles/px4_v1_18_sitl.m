function entries = px4_v1_18_sitl()
%PX4_V1_18_SITL Parameters of the PX4 v1.18.0 airframe 4001_gz_x500 as shipped, for comparison with gz logs.
%   The plant is the same in both profiles (SDF geometry, rigid_body_params); only the allocator geometry, the thrust
%   model factor and the hover thrust differ (config/profiles/x500_corrected.m). PX4 names and units verbatim (D27).
%   Source: ROMFS/px4fmu_common/init.d-posix/airframes/4001_gz_x500 (CA_ROTOR0..3_PX/PY/KM, MPC_THR_HOVER 0.6; PZ keeps the default 0);
%   THR_MDL_FAC keeps the PX4 default 0 (D-7). The rotor positions are PX4's own, which do not match the SDF
%   (0.13/0.22/0.20 m against 0.174 m): that mismatch is kept on purpose (D-6).
    p = struct( ...
        "CA_ROTOR0_PX", 0.13, "CA_ROTOR0_PY", 0.22, "CA_ROTOR0_PZ", 0, "CA_ROTOR0_KM", 0.05, ...        % m, m, m, - (front right)
        "CA_ROTOR1_PX", -0.13, "CA_ROTOR1_PY", -0.2, "CA_ROTOR1_PZ", 0, "CA_ROTOR1_KM", 0.05, ...       % rear left
        "CA_ROTOR2_PX", 0.13, "CA_ROTOR2_PY", -0.22, "CA_ROTOR2_PZ", 0, "CA_ROTOR2_KM", -0.05, ...      % front left
        "CA_ROTOR3_PX", -0.13, "CA_ROTOR3_PY", 0.2, "CA_ROTOR3_PZ", 0, "CA_ROTOR3_KM", -0.05, ...       % rear right
        "THR_MDL_FAC", 0, ...                                                         % -, linear thrust model
        "MPC_THR_HOVER", 0.6);                                                        % -, normalised thrust
    entries.px4_v1_18_sitl = p;
end
