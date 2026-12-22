classdef runCampaignTest < matlab.unittest.TestCase
    % tools/run_campaign.m and config/scenario/first_flight_cases.m (issue #99). Short cases through run_loop check the runner;
    % the +10 % mass hover runs in full against its limits. The complete 9-case campaign takes minutes and repeats the flights
    % of tests/firstFlightAcceptanceTest.m, so it is run for the PR, not in check.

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

    methods (Test, TestTags = {'FF-24', 'FF-25'})
        function hoverWithTenPercentMoreMass(testCase)
            [results, gates] = run_campaign(testCase.pick("mass_hover"), 1);
            testCase.log(1, formattedDisplayText(gates));
            testCase.verifyEqual(gates.id, ["FF-24"; "FF-25"]);
            testCase.verifyTrue(results.pass, "every limit holds");
            % The prediction (0.160 m), not only its limit: a run at the nominal mass would deviate 0.015 m.
            testCase.verifyEqual(gates.value(1), 0.160, "RelTol", 0.3, "predicted largest deviation, m");
        end
    end

    methods (Test)
        function theSetHasNineCases(testCase)
            names = [testCase.Cases.name];
            testCase.verifyEqual(names, ["roll_step", "pitch_step", "yaw_step", "trim_hover", "impulse", "mass_hover", ...
                "full_flight", "full_flight_mass_110", "full_flight_inertia_110"]);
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
            c = testCase.shortHover();
            c.events = testCase.pick("impulse").events;
            c.events.start_s = 0.02;
            c.events.duration_s = 0.02;
            [a, gatesA] = run_campaign(c, 1);
            [b, gatesB] = run_campaign(c, 1);
            testCase.verifyEqual(removevars(b, "wall_s"), removevars(a, "wall_s"));
            testCase.verifyEqual(gatesB, gatesA);
            testCase.verifyGreaterThan(gatesA.value(1), 0, "the impulse moves the vehicle");
        end

        function sweptVariableThatMovesNothingFails(testCase)
            % The seed feeds nothing yet: a seed sweep is reported, not passed. A mass sweep moves the output.
            base = testCase.shortHover();
            seed = base;
            seed.name = "seed";
            seed.varies = "good";
            seed.seed = 2;
            mass = base;
            mass.name = "mass";
            mass.varies = "good";
            mass.mass_factor = 1.001;
            results = run_campaign([base, seed, mass], 1);
            testCase.verifyEqual(results.pass, [true; false; true]);
            testCase.verifySubstring(results.error(2), "seed moves no output");
        end

        function failingRunIsARowNotAStop(testCase)
            bad = testCase.shortHover();
            bad.name = "bad";
            bad.duration_s = 0.0011;   % not a multiple of 2 ms
            results = run_campaign([bad, testCase.shortHover()], 1);
            testCase.verifyEqual(results.pass, [false; true]);
            testCase.verifySubstring(results.error(1), "duration_s");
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

        function timelineBecomesTheRunLoopConfig(testCase)
            [cfg, runner] = case_config(testCase.pick("yaw_step"));
            testCase.verifyEqual(runner, "run_loop");
            testCase.verifyEqual(cfg.attitude_sp_times_s, [0 0.5]);
            testCase.verifyEqual(cfg.attitude_sp_q(:, 1), [1; 0; 0; 0]);
            testCase.verifyEqual(cfg.attitude_sp_q(:, 2), [cos(pi / 36); 0; 0; sin(pi / 36)], "AbsTol", 1e-15);
            [cfg, runner] = case_config(testCase.pick("impulse"));
            testCase.verifyEqual(runner, "run_loop");
            testCase.verifyEqual(cfg.external_wrench_events, struct("start_s", 20, "duration_s", 0.2, "force_frd_n", [1; 0; -1], ...
                "torque_frd_nm", [0.1; 0; 0]));
            testCase.verifyEqual(cfg.position_sp, [0; 0; -10]);
            [cfg, runner] = case_config(testCase.pick("full_flight_mass_110"));
            testCase.verifyEqual(runner, "run_flight");
            testCase.verifyEqual([cfg.mass_factor, cfg.inertia_factor], [1.1, 1]);
        end

        function hoverThrustCarriesTheNominalWeight(testCase)
            % 0.5963 on x500_corrected (config/profiles/x500_corrected.m), also for a heavier vehicle: the controller's trim.
            testCase.verifyEqual(case_config(testCase.pick("trim_hover")).thrust_sp, [0; 0; -0.5963], "AbsTol", 1e-4);
            testCase.verifyEqual(case_config(testCase.pick("mass_hover")).thrust_sp, case_config(testCase.pick("trim_hover")).thrust_sp);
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

        function hoverMetricsOfASyntheticLog(testCase)
            c = testCase.pick("mass_hover");
            t = (0:20)';
            state = repmat([0 0 -10 0 0 0 1 0 0 0 0 0 0], 21, 1);
            state(3, 3) = -9.8;      % 2 s
            state(11, 1) = 0.05;     % 10 s, before 10.3 s
            state(12, 1) = 0.007;    % 11 s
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

        function c = shortHover(testCase)
            c = testCase.pick("trim_hover");
            c.name = "good";
            c.duration_s = 0.1;
        end
    end
end
