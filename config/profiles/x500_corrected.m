function entries = x500_corrected()
%X500_CORRECTED Allocator and thrust parameters made consistent with the x500 plant; the acceptance gates run on it.
%   Same fields as px4_v1_18_sitl, same plant. CA_ROTOR positions and moment ratio match the SDF geometry
%   (+-0.174 m, 0.06 m up, momentConstant 0.016; PX4-gazebo-models bb0b9cf9, models/x500_base and models/x500; PX4 v1.18.0
%   names). THR_MDL_FAC 0.67
%   is the fit of PX4's thrust model to the gz quadratic motor map (rms error 0.008 of the maximum thrust, D-7).
%   MPC_THR_HOVER 0.59: with THR_MDL_FAC 0.67 the exact normalised hover thrust is 0.5963, so the Z integrator carries 0.006
%   (D-5). PX4 names and units verbatim (D27); the rotor order is the PX4 order (ADR-0002 D18).
    a = 0.174;   % m
    z = -0.06;   % m, FRD: rotors 0.06 m above the body origin; without effect while the thrust axes are upright (#359)
    k = 0.016;   % moment ratio, momentConstant
    p = struct( ...
        "CA_ROTOR0_PX", a, "CA_ROTOR0_PY", a, "CA_ROTOR0_PZ", z, "CA_ROTOR0_KM", k, ...
        "CA_ROTOR1_PX", -a, "CA_ROTOR1_PY", -a, "CA_ROTOR1_PZ", z, "CA_ROTOR1_KM", k, ...
        "CA_ROTOR2_PX", a, "CA_ROTOR2_PY", -a, "CA_ROTOR2_PZ", z, "CA_ROTOR2_KM", -k, ...
        "CA_ROTOR3_PX", -a, "CA_ROTOR3_PY", a, "CA_ROTOR3_PZ", z, "CA_ROTOR3_KM", -k, ...
        "THR_MDL_FAC", 0.67, ...
        "MPC_THR_HOVER", 0.59);
    entries.x500_corrected = p;
end
