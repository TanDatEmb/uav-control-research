function entries = scenario_impulse()
%SCENARIO_IMPULSE Force and torque impulse in position hold in the air (issue #57, one dictionary entry). Size and duration
%   come from the prediction on #57 (peak deviation 48 mm, 5 mm left 5 s after the impulse).
    entries.scenario_impulse = struct( ...
        "seed", 1, ...                          % reserved for the sensors of a later milestone
        "duration_s", 30.2, ...                 % s, ends 10 s after the impulse
        "position_ned_m", [0; 0; -10], ...      % m NED, start and hold position
        "impulse_start_s", 20, ...              % s, after the Z integrator has settled (MPC_THR_HOVER is not exact)
        "impulse_duration_s", 0.2, ...          % s
        "force_frd_n", [1; 0; -1], ...          % N, FRD at the body origin
        "torque_frd_nm", [0.1; 0; 0]);          % N m, FRD
end
