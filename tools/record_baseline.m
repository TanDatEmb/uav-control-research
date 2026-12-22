function file = record_baseline(file)
%RECORD_BASELINE Record the first-flight baseline from models/uav_first_flight.slx (issue #99).
%   record_baseline() flies the default first flight and writes tests/baselines/first_flight.mat: signals (see
%   first_flight_signals) and one tolerance per signal, for tools/compare_baseline.m. Run it only when a change of the results
%   is intended, and state the cause in the PR (AGENTS.md rule 15). Needs the project open.
%   Tolerances: the same model on the same data repeats bit for bit; 1e-7 is the frozen quaternion and body-rate limit of
%   ADR-0001 D6, used for the position too (tighter than class 1a of ADR-0006 D60, 1e-6 m, so that 1e-6 m is caught).
    if nargin < 1
        file = fullfile(fileparts(fileparts(mfilename("fullpath"))), "tests", "baselines", "first_flight.mat");
    end
    [~, ~, cfg] = models.firstFlightSetup();
    signals = first_flight_signals(run_flight(cfg));
    tolerance = struct("position_ned_m", 1e-7, "attitude_q_wb", 1e-7, "body_rates_rad_s", 1e-7);
    if ~isfolder(fileparts(file))
        mkdir(fileparts(file));
    end
    save(file, "signals", "tolerance", "-v7");
end
