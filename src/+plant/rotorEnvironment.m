function env = rotorEnvironment(x, wind_ned_m_s, air_density_kg_m3, ground_z_ned_m)
%ROTORENVIRONMENT RotorEnvironment bus from the start-of-step plant state x_k (ADR-0005 D34, D35).
%   env = plant.rotorEnvironment(x, wind_ned_m_s, air_density_kg_m3, ground_z_ned_m)
%     x                  13x1 plant state [pos NED m; vel NED m/s; q wxyz FRD to NED; rates FRD rad/s] (ADR-0001)
%     wind_ned_m_s       3x1 wind velocity, NED (L0: zero)
%     air_density_kg_m3  air density (L0: 1.225)
%     ground_z_ned_m     ground height, NED down positive (config/vehicle/ground_contact_params.m)
%   env.air_velocity_frd_m_s = body velocity minus wind at the origin, in FRD; body_rates_frd_rad_s = x(11:13);
%   height_agl_m = ground_z_ned_m - x(3); down_axis_frd = NED down [0; 0; 1] in FRD. Rotations through src/+frames.
%   +plant is an allow-listed truth reader (ADR-0001 D10).
    q = x(7:10);
    env = struct("air_density_kg_m3", air_density_kg_m3, ...
        "air_velocity_frd_m_s", frames.rotateWorldToBody(q, x(4:6) - wind_ned_m_s), ...
        "body_rates_frd_rad_s", x(11:13), ...
        "height_agl_m", ground_z_ned_m - x(3), ...
        "down_axis_frd", frames.rotateWorldToBody(q, [0; 0; 1]));
end
