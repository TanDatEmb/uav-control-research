function entries = body_aero_params()
%BODY_AERO_PARAMS Aerodynamics of the airframe without rotors (one dictionary entry), L0: no force.
%   drag_area_m2 is C_D A along the FRD axes, read at L1 (aero.BodyAeroModel.quadraticDrag) only. Estimates, to be
%   calibrated on hardware later (docs/PLANT_ARCHITECTURE.md 11.2):
%     x, y  0.020: comparable airframes without rotors, D/q 0.017 to 0.023 m^2 (Russell et al. 2016, Fig. 30, read from the plot)
%     z     0.040: plan area about 0.038 m^2 times C_D 1.1, +-40 %
    entries.body_aero_params = struct( ...
        "level", struct("body_aero", aero.BodyAeroModel.none), ...
        "drag_area_m2", [0.020; 0.020; 0.040]);   % m^2
end
