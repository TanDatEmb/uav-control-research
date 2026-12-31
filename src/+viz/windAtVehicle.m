function [time_s, wind] = windAtVehicle(log)
%WINDATVEHICLE Velocity of the air at the vehicle, NED, from a run_flight log, without a wind signal (issue #408).
%   [time_s, wind] = viz.windAtVehicle(log) is the estimated velocity minus the velocity relative to the air that the rotors see
%   (rotor_environment, FRD: body minus air, as plant.rotorEnvironment makes it), turned to NED by the estimated attitude: wind = v - R * air. At most about 4000 samples, taken evenly
%   from the times of vehicle_local_position inside the time that the three topics share; wind is N x 3 (north, east, down). A log without rotor_environment gives empty arrays.
%   It reads the estimate topics and the rotor environment, never a groundtruth topic.
    arguments
        log (1, 1) struct
    end
    s = log.signals; time_s = zeros(0, 1); wind = zeros(0, 3);
    if ~all(isfield(s, ["rotor_environment", "vehicle_local_position", "vehicle_attitude"])), return, end
    position = s.vehicle_local_position; tp = seconds(position.Time);
    te = seconds(s.rotor_environment.Time); ta = seconds(s.vehicle_attitude.Time);
    if min([numel(tp), numel(te), numel(ta)]) < 2, return, end
    inside = find(tp >= max([te(1), ta(1)]) & tp <= min([te(end), ta(end)]));   % no extrapolation at the ends
    if isempty(inside), return, end
    pick = inside(round(linspace(1, numel(inside), min(numel(inside), 4000))).'); time_s = tp(pick);
    air = interp1(te, s.rotor_environment.air_velocity_frd_m_s, time_s, "linear");
    q = interp1(ta, s.vehicle_attitude.q, time_s, "linear"); q = q ./ vecnorm(q, 2, 2);   % between two samples of one step: nearly the same attitude
    v = [position.vx(pick), position.vy(pick), position.vz(pick)]; wind = zeros(numel(pick), 3);
    for k = 1:numel(pick)
        wind(k, :) = v(k, :) - frames.rotateBodyToWorld(q(k, :).', air(k, :).').';
    end
end
