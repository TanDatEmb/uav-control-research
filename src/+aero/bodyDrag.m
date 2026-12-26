function body_aero = bodyDrag(rotor_environment, p_body_aero)
%BODYDRAG Aerodynamic force of the airframe without rotors (issue #63, docs/PLANT_ARCHITECTURE.md 11.2).
%   body_aero = aero.bodyDrag(rotor_environment, p_body_aero)
%     rotor_environment  RotorEnvironment bus: air_velocity_frd_m_s (3x1, body minus wind, FRD), air_density_kg_m3
%     p_body_aero        body_aero_params (config/vehicle/body_aero_params.m): level.body_aero (non-tunable) and
%                        drag_area_m2 (3x1, m^2, C_D A along the FRD axes, L1 only)
%     body_aero          ExternalWrench bus: force_frd_n (3x1 N) and torque_frd_nm (3x1 N m) at the body origin, FRD
%   Levels:
%     none           zero
%     quadraticDrag  F = -(1/2) rho |v_a| diag(C_D A) v_a, torque 0. With equal areas the force opposes the air velocity in
%                    every direction. The linear rotor drag belongs to the propeller (gzFull), so nothing counts twice.
%   Code generation compatible. The caller checks the inputs, as for propulsion.rotorStep.
%   Doc: docs/live/math_environment.m#body_drag
    body_aero = struct("force_frd_n", zeros(3, 1), "torque_frd_nm", zeros(3, 1));
    if p_body_aero.level.body_aero == aero.BodyAeroModel.quadraticDrag   % if, not switch: faster on an enum at 4 kHz
        v = rotor_environment.air_velocity_frd_m_s;
        speed = sqrt(v(1)^2 + v(2)^2 + v(3)^2);
        body_aero.force_frd_n = -0.5 * rotor_environment.air_density_kg_m3 * speed * (p_body_aero.drag_area_m2 .* v);
    elseif p_body_aero.level.body_aero ~= aero.BodyAeroModel.none
        error("aero:params", "This body aerodynamics level is not implemented.");
    end
end
