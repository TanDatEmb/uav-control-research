function log = run_flight(cfg, model)
%RUN_FLIGHT Run models/uav_first_flight.slx for a run_loop cfg and return its logs (issue #56).
%   log = run_flight(cfg) takes the cfg of tools/run_loop.m (profile inside cfg): a flight sequence from the ground, or a
%   start in the air with position control or an attitude timeline. cfg needs attitude_control. p, ic and k come from
%   models.firstFlightSetup(cfg) and replace those of the model workspace for this run only (tools/sim_flight.m), so
%   the model file never turns dirty. log = run_flight(cfg, model) runs another build of the model (a loaded model
%   name or an .slx file; tests build into a temporary folder).
%   log fields:
%     signals   struct, one timetable per logged signal of the model (bus elements as variables, time in s);
%     time_s, state, motor_cmd_rad_s, rotor_speed_rad_s: as in run_loop, at 4 kHz from t = 0; rotor_speed_rad_s is
%               taken one step later than the rotor block output, as run_loop logs it before the G0 step.
%     sim_time_s  wall-clock time of sim, s.
%   Error id: run_flight:config.
    if nargin < 2
        [in, p, ic] = flight_input(cfg);
    else
        [in, p, ic] = flight_input(cfg, model);
    end
    clock = tic;
    out = sim_flight(in);
    elapsed = toc(clock);
    log = flight_log(out, p, ic);
    log.sim_time_s = elapsed;
end
