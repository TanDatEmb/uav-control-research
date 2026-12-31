function [time_s, wind] = windAtVehicle(log)
%WINDATVEHICLE Velocity of the air at the vehicle, NED, from a run_flight log, without a wind signal (issue #408).
%   [time_s, wind] = viz.windAtVehicle(log) is the estimated velocity minus the velocity relative to the air that the rotors see
%   (rotor_environment, FRD), turned to NED by the estimated attitude: wind = v - R * air. At most about 4000 samples, taken evenly
%   from the times of vehicle_local_position; wind is N x 3 (north, east, down). A log without rotor_environment gives empty arrays.
%   It reads the estimate topics and the rotor environment, never a groundtruth topic.
    arguments
        log (1, 1) struct
    end
    s = log.signals; time_s = zeros(0, 1); wind = zeros(0, 3);
    if ~all(isfield(s, ["rotor_environment", "vehicle_local_position", "vehicle_attitude"])), return, end
    position = s.vehicle_local_position; tp = seconds(position.Time);
    pick = round(linspace(1, numel(tp), min(numel(tp), 4000))).'; time_s = tp(pick);
    te = seconds(s.rotor_environment.Time); air = interp1(te, s.rotor_environment.air_velocity_frd_m_s, time_s, "linear", "extrap");
    ta = seconds(s.vehicle_attitude.Time); at = interp1(ta, (1:numel(ta)).', time_s, "nearest", "extrap");
    q = s.vehicle_attitude.q(at, :); q = q ./ vecnorm(q, 2, 2);
    v = [position.vx(pick), position.vy(pick), position.vz(pick)]; wind = zeros(numel(pick), 3);
    for k = 1:numel(pick)
        wind(k, :) = v(k, :) - frames.rotateBodyToWorld(q(k, :).', air(k, :).').';
    end
end
