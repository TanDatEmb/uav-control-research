function entries = motor_params()
%MOTOR_PARAMS X500 motor dynamics and simulation output range (one dictionary entry).
%   Sources (BSD-3-Clause), PX4-gazebo-models bb0b9cf9 (the submodule pinned at PX4 v1.18.0), models/x500/model.sdf
%   (gz-sim multicopter motor model plugin, same constants for the four rotors): timeConstantUp 0.0125 s,
%   timeConstantDown 0.025 s. Output range: PX4-Autopilot v1.18.0 ROMFS/px4fmu_common/init.d-posix/airframes/
%   4001_gz_x500 (SIM_GZ_EC_MIN1..4 150, SIM_GZ_EC_MAX1..4 1000) and src/modules/simulation/gz_bridge/module.yaml
%   (SIM_GZ_EC_DIS default 0). One value for all channels. PX4 parameter names and units are verbatim (D27): rad/s.
%   Rotor speed at command 0 and 1 also lives in rigid_body_params (motor_speed_min_rad_s, motor_speed_max_rad_s),
%   which the plant thrust map reads; a test keeps both in step.
    entries.motor_params = struct( ...
        "time_constant_up_s", 0.0125, ...        % s, first-order lag when the rotor speeds up
        "time_constant_down_s", 0.025, ...       % s, when it slows down
        "SIM_GZ_EC_MIN", 150, ...                % rad/s, rotor speed for actuator_outputs at normalised command 0
        "SIM_GZ_EC_MAX", 1000, ...               % rad/s, at command 1
        "SIM_GZ_EC_DIS", 0);                     % rad/s, output while disarmed
end
