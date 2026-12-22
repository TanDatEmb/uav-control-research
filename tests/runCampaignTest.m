classdef runCampaignTest < matlab.unittest.TestCase
    % tools/run_campaign.m and config/scenario/first_flight_cases.m (issue #99). Short cases on the model check the
    % runner; the +10 % mass hover runs in full against its limits. The complete campaign takes minutes and repeats the flights
    % of tests/firstFlightAcceptanceTest.m, so it is run for the PR, not in check. Needs the project open (bus types).

    properties
        Cases    % the first-flight set
    end

    methods (TestClassSetup)
        function setUp(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            for folder = ["src", "tools", "config", "config/vehicle", "config/profiles", "config/scenario"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
            testCase.Cases = first_flight_cases();
        end
    end

    methods (Test, TestTags = {'FF-24', 'FF-25', 'FF-31'})
        function hoverWithTenPercentMoreMass(testCase)
            [results, gates] = run_campaign(testCase.pick("mass_plus_10"), 1);
            testCase.log(1, formattedDisplayText(gates));
            testCase.verifyEqual(gates.id, ["FF-24"; "FF-25"; "FF-31"]);
            testCase.verifyTrue(results.pass, "every limit holds");
            % The prediction (0.160 m), not only its limit: a run at the nominal mass would deviate 0.015 m.
            testCase.verifyEqual(gates.value(1), 0.160, "RelTol", 0.3, "predicted largest deviation, m");
        end
    end

    methods (Test)
        function theSetIsTheOneOfTheOwner(testCase)
            % 9 cases (Owner 2026-12-22 on #99) and the optional tenth, the full flight with 1.1 x inertia.
            names = [testCase.Cases.name];
            testCase.verifyEqual(names, ["first_flight", "trim_hover", "mass_plus_10", "impulse", "roll_step", "pitch_step", ...
                "yaw_step", "pos_xy_1m", "pos_z_0p5m", "first_flight_inertia_110"]);
            r = readtable(fullfile(fileparts(fileparts(mfilename("fullpath"))), "docs", "requirements.csv"), "TextType", "string", ...
                "Delimiter", ",");
            testCase.verifyEqual(unique(split(join(r.cases, " "))), unique([testCase.Cases.gates_of])', "every limit has its case");
        end

        function limitsDecideThePass(testCase)
            % A 0.1 s hover at the exact thrust passes; with a wrong mass it leaves 0.05 deg / 1 mm and fails FF-21 by name.
            good = testCase.shortHover();
            bad = good;
            bad.name = "bad";
            bad.mass_factor = 2;
            [results, gates] = run_campaign([good, bad], 1);
            testCase.verifyEqual(results.name, ["good"; "bad"]);
            testCase.verifyEqual(results.pass, [true; false]);
            testCase.verifyEqual(results.failed, [""; "FF-21"]);
            testCase.verifyEqual(gates.pass, [true; true; false; true]);
            % free fall at g / 2 for 0.1 s: 0.0245 m
            testCase.verifyEqual(gates.value(3), 9.80665 / 2 * 0.1 ^ 2 / 2, "RelTol", 1e-3);
            testCase.verifyEqual(results.mass_factor, [1; 2]);
            testCase.verifyEqual(results.seed, [1; 1]);
            testCase.verifyMatches(results.commit(1), "^[0-9a-f]{40}(-dirty)?$");
            testCase.verifyGreaterThan(results.wall_s, 0);
        end

        function sameCasesGiveTheSameTable(testCase)
            good = testCase.shortHover();
            bad = good;
            bad.name = "bad";
            bad.mass_factor = 2;
            [a, gatesA] = run_campaign([good, bad], 1);
            [b, gatesB] = run_campaign([good, bad], 1);
            testCase.verifyEqual(removevars(b, "wall_s"), removevars(a, "wall_s"));
            testCase.verifyEqual(gatesB, gatesA);
            testCase.verifyGreaterThan(gatesA.value(3), 0.01, "the second case moves");
        end

        function sweptVariableThatMovesNothingFails(testCase)
            % The seed feeds nothing yet: a seed sweep is reported, not passed. A mass sweep moves the output (its limits,
            % those of the trim hover, are not used here).
            base = testCase.shortHover();
            seed = base;
            seed.name = "seed";
            seed.varies = "good";
            seed.seed = 2;
            mass = base;
            mass.name = "mass";
            mass.gates_of = "";
            mass.varies = "good";
            mass.mass_factor = 2;
            results = run_campaign([base, seed, mass], 1);
            testCase.verifyEqual(results.pass, [true; false; true]);
            testCase.verifySubstring(results.error(2), "seed moves no output");
        end

        function everySideOfALimitDecides(testCase)
            % max and min include the limit, below does not; a missing or NaN metric is a missed limit.
            limits = table(["L-1"; "L-2"; "L-3"; "L-4"], ["x"; "x y"; "x"; "y"], ["a"; "b"; "c"; "a"], ["max"; "min"; "below"; "max"], ...
                [1; 2; 3; 9], repmat("m", 4, 1), 'VariableNames', ["id", "cases", "metric", "side", "limit", "unit"]);
            c = struct("name", "case", "gates_of", "x");
            pass = @(a, b, c3) check_limits(c, struct("a", a, "b", b, "c", c3), limits).pass';
            testCase.verifyEqual(pass(1, 2, 2.9), [true true true]);
            testCase.verifyEqual(pass(1.1, 1.9, 3), [false false false]);
            testCase.verifyEqual(pass(0.9, 2.1, 3.1), [true true false]);
            testCase.verifyEqual(pass(NaN, NaN, NaN), [false false false]);
            rows = check_limits(c, struct("a", 0), limits);
            testCase.verifyEqual(rows.id, ["L-1"; "L-2"; "L-3"], "only the limits of the case");
            testCase.verifyEqual(rows.pass, [true; false; false]);
            c.gates_of = "";
            testCase.verifyEmpty(check_limits(c, struct("a", 0), limits));
            limits.side(1) = "around";
            c.gates_of = "x";
            testCase.verifyError(@() check_limits(c, struct("a", 0), limits), "run_campaign:cases");
        end

        function positionStepThatStopsShortFails(testCase)
            % Settles well at 0.9 m of the 1 m step: only the steady-state error catches it.
            c = testCase.pick("pos_xy_1m");
            t = (0:0.02:25)';
            state = [0.9 * (t >= 11), zeros(numel(t), 1), -10 * ones(numel(t), 1), zeros(numel(t), 10)];
            rows = check_limits(c, eval.caseMetrics(c, struct(), struct("time_s", t, "state", state)), testCase.limits());
            testCase.verifyEqual(rows.id(~rows.pass), "FF-27");
        end

        function disturbanceThatDoesNotActFails(testCase)
            still = struct("time_s", (0:0.1:31)', "state", repmat([0 0 -10 0 0 0 1 0 0 0 0 0 0], 311, 1));
            for name = ["impulse", "FF-30"; "mass_plus_10", "FF-31"]'
                c = testCase.pick(name(1));
                rows = check_limits(c, eval.caseMetrics(c, struct(), still), testCase.limits());
                testCase.verifyEqual(rows.id(~rows.pass), name(2));
            end
        end

        function failingRunIsARowNotAStop(testCase)
            bad = testCase.shortHover();
            bad.name = "bad";
            bad.duration_s = 0.0011;   % not a multiple of 2 ms
            other = testCase.shortHover();
            other.varies = "bad";   % differs in duration_s only
            results = run_campaign([bad, other], 1);
            testCase.verifyEqual(results.pass, [false; false]);
            testCase.verifySubstring(results.error(1), "duration_s");
            testCase.verifySubstring(results.error(2), "no result");
        end

        function badCampaignsAreRejected(testCase)
            c = testCase.shortHover();
            testCase.verifyError(@() run_campaign([c, c], 1), "run_campaign:cases", "a name twice");
            other = c;
            other.name = "other";
            other.varies = "nobody";
            testCase.verifyError(@() run_campaign([c, other], 1), "run_campaign:cases", "unknown base");
            other.varies = "good";
            testCase.verifyError(@() run_campaign([c, other], 1), "run_campaign:cases", "nothing varies");
            other.mass_factor = 1.1;
            other.inertia_factor = 1.1;
            testCase.verifyError(@() run_campaign([c, other], 1), "run_campaign:cases", "two variables at once");
            other = c;
            other.gates_of = "no_such_case";
            testCase.verifyError(@() run_campaign(other, 1), "run_campaign:cases", "no limits");
        end

        function timelineBecomesTheConfig(testCase)
            cfg = case_config(testCase.pick("yaw_step"));
            testCase.verifyEqual(cfg.attitude_sp_times_s, [0 0.5]);
            testCase.verifyEqual(cfg.attitude_sp_q(:, 1), [1; 0; 0; 0]);
            testCase.verifyEqual(cfg.attitude_sp_q(:, 2), [cos(pi / 36); 0; 0; sin(pi / 36)], "AbsTol", 1e-15);
            cfg = case_config(testCase.pick("impulse"));
            testCase.verifyEqual(cfg.external_wrench_events, struct("start_s", 20, "duration_s", 0.2, "force_frd_n", [1; 0; -1], ...
                "torque_frd_nm", [0.1; 0; 0]));
            testCase.verifyEqual(cfg.position_sp, [0; 0; -10]);
            cfg = case_config(testCase.pick("pos_z_0p5m"));
            testCase.verifyEqual(cfg.position_sp_times_s, [0 10]);
            testCase.verifyEqual(cfg.position_sp, [0 0; 0 0; -10 -10.5]);
            cfg = case_config(testCase.pick("first_flight_inertia_110"));
            testCase.verifyEqual([cfg.mass_factor, cfg.inertia_factor], [1, 1.1]);
        end

        function eventsThatCannotRunAreRejected(testCase)
            tilt = testCase.pick("roll_step").events;
            move = testCase.pick("pos_xy_1m").events;
            c = testCase.pick("first_flight");
            c.events = tilt;
            testCase.verifyError(@() case_config(c), "run_campaign:cases", "setpoint event in a flight sequence");
            c = testCase.pick("pos_xy_1m");
            c.events = [move, tilt];
            testCase.verifyError(@() case_config(c), "run_campaign:cases", "attitude event with the position loop closed");
            c = testCase.pick("roll_step");
            c.events = move;
            testCase.verifyError(@() case_config(c), "run_campaign:cases", "position event with the position loop open");
            c.events = tilt;
            c.events.duration_s = 1;
            testCase.verifyError(@() case_config(c), "run_campaign:cases", "a setpoint holds until the next one");
            c.events = tilt;
            c.events.type = "gust";
            testCase.verifyError(@() case_config(c), "run_campaign:cases", "unknown type");
        end

        function hoverThrustCarriesTheNominalWeight(testCase)
            % 0.5963 on x500_corrected (config/profiles/x500_corrected.m), also for a heavier vehicle: the controller's trim.
            testCase.verifyEqual(case_config(testCase.pick("trim_hover")).thrust_sp, [0; 0; -0.5963], "AbsTol", 1e-4);
            testCase.verifyEqual(case_config(testCase.pick("mass_plus_10")).thrust_sp, case_config(testCase.pick("trim_hover")).thrust_sp);
        end

        function attitudeStepMetricsOfASyntheticLog(testCase)
            % Pitch ramps from 0 to 10.05 deg in 1 s from 0.5 s on, roll stays at -0.3 deg.
            c = testCase.pick("pitch_step");
            t = (0:0.002:4)';
            pitch = frames.degToRad(10.05) * min(max(t - 0.5, 0), 1);
            roll = frames.degToRad(-0.3);
            state = zeros(numel(t), 13);
            for k = 1:numel(t)
                state(k, 7:10) = frames.quatMultiply(frames.quatFromRotationVector([0; pitch(k); 0]), ...
                    frames.quatFromRotationVector([roll; 0; 0]))';
            end
            m = eval.caseMetrics(c, struct(), struct("time_s", t, "state", state));
            testCase.verifyEqual(m.rise_s, 0.8, "AbsTol", 0.0021);
            testCase.verifyEqual(m.steady_error_deg, 0.05, "AbsTol", 1e-9);
            testCase.verifyEqual(m.cross_axis_deg, 0.3, "AbsTol", 1e-9);
        end

        function positionStepMetricsOfASyntheticLog(testCase)
            % Up 0.5 m at 10 s: peak 0.52 m until 12 s, then 0.501 m. Overshoot (0.52 - 0.501) / 0.501, steady error 1 mm.
            c = testCase.pick("pos_z_0p5m");
            t = (0:0.02:25)';
            height = 0.52 * (t >= 11 & t < 12) + 0.501 * (t >= 12);
            state = [zeros(numel(t), 2), -10 - height, zeros(numel(t), 10)];
            m = eval.caseMetrics(c, struct(), struct("time_s", t, "state", state));
            testCase.verifyEqual(m.z_settle_s, 2, "AbsTol", 1e-9);
            testCase.verifyEqual(m.z_overshoot_pct, 100 * 0.019 / 0.501, "AbsTol", 1e-9);
            testCase.verifyEqual(m.z_error_pct, 0.2, "AbsTol", 1e-9);
            testCase.verifyFalse(isfield(m, "xy_settle_s"));
        end

        function hoverMetricsOfASyntheticLog(testCase)
            c = testCase.pick("mass_plus_10");
            t = (0:20)';
            state = repmat([0 0 -10 0 0 0 1 0 0 0 0 0 0], 21, 1);
            state(3, 3) = -9.8;      % 2 s
            state(11, 1) = 0.05;     % 10 s, before 10.3 s
            state(12, 1) = 0.004;    % 11 s, the first sample of the window
            state(16, 1) = 0.007;    % 15 s, the largest one
            m = eval.caseMetrics(c, struct(), struct("time_s", t, "state", state));
            testCase.verifyEqual(m.peak_deviation_m, 0.2, "AbsTol", 1e-12);
            testCase.verifyEqual(m.late_deviation_m, 0.007, "AbsTol", 1e-12);
            testCase.verifyEqual(m.attitude_error_max_deg, 0);
        end
    end

    methods (Access = private)
        function c = pick(testCase, name)
            c = testCase.Cases([testCase.Cases.name] == name);
        end

        function r = limits(~)
            r = readtable(fullfile(fileparts(fileparts(mfilename("fullpath"))), "docs", "requirements.csv"), "TextType", "string", ...
                "Delimiter", ",");
        end

        function c = shortHover(testCase)
            c = testCase.pick("trim_hover");
            c.name = "good";
            c.duration_s = 0.1;
        end
    end
end
