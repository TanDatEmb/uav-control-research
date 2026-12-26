classdef modelAirStartTest < matlab.unittest.TestCase
    % models/uav_first_flight.slx beyond the nominal ground start (issue #99): starts in the air with an attitude or position
    % setpoint timeline, external wrench events, and mass and inertia factors (ADR-0006 D57). tools/run_loop.m is the
    % reference; tests/modelEquivalenceTest.m covers the nominal flight. Tolerance classes of ADR-0006 D60: position 1a
    % (1e-6 m), motor command without a touchdown 1b (3e-7 rad/s), events 1d. No new class.
    % Needs the project open (bus types from model_data.sldd).

    methods (TestClassSetup)
        function setUp(testCase)
            root = string(fileparts(fileparts(mfilename("fullpath"))));
            for folder = ["src", "tools", "tests", "config", "config/vehicle", "config/alloc", "config/ctrl", ...
                    "config/estimator", "config/profiles", "config/env", "config/power"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
            cache = sharedFlight.cache();
            previous = Simulink.fileGenControl("getConfig");
            Simulink.fileGenControl("set", "CacheFolder", cache, "CodeGenFolder", cache);
            testCase.addTeardown(@() Simulink.fileGenControl("set", "CacheFolder", previous.CacheFolder, ...
                "CodeGenFolder", previous.CodeGenFolder));
            testCase.addTeardown(@() modelEquivalenceTest.close());
            modelEquivalenceTest.close();
        end
    end

    methods (Test)
        function groundStartWithFactorsMatchesRunLoop(testCase)
            % Takeoff of a vehicle with 1.1 x mass and 1.1 x inertia, at rest on the ground at its true weight.
            cfg = runLoopGoldenTest.firstFlight();
            cfg.duration_s = 6;
            cfg.mass_factor = 1.1;
            cfg.inertia_factor = 1.1;
            vehicle = rigid_body_params().rigid_body_params;
            vehicle.mass_kg = 1.1 * vehicle.mass_kg;
            cfg.initial_state = plant.groundRestState(vehicle, ground_contact_params().ground_contact_params);
            [a, ev] = run_loop(cfg);
            b = run_flight(cfg);
            modelEquivalenceTest.verifySplit(testCase, "ground start, factors 1.1, 6 s", a, ev, b, false, [3e-7, 3e-7]);
            modelEquivalenceTest.verifyEvents(testCase, modelEquivalenceTest.loopEvents(a, ev), ...
                modelEquivalenceTest.modelEvents(b, numel(a.time_s), a.time_s(2)), a.time_s);
            testCase.verifyTrue(any(ev.sequence_taken_off), "the heavier vehicle takes off");
            bus = b.signals.mass_properties;
            testCase.verifyEqual(bus.mass_kg(1), vehicle.mass_kg, "RelTol", 1e-15);
        end

        function attitudeTimelineMatchesRunLoop(testCase)
            % Position loop open, thrust held; two setpoints and a yaw rate feed-forward.
            cfg = modelAirStartTest.air(2);
            cfg.inertia_factor = 1.25;
            cfg.attitude_sp_times_s = [0 0.5 1.2];
            cfg.attitude_sp_q = [[1; 0; 0; 0], frames.quatFromRotationVector([0.17; 0; 0]), frames.quatFromRotationVector([0; -0.1; 0.05])];
            cfg.yawspeed_ff_rad_s = 0.02;
            a = testCase.verifyAirRun("attitude timeline 2 s", cfg);
            testCase.verifyGreaterThan(max(abs(a.state(:, 8))), 0.05, "the roll step is flown");
        end

        function positionTimelineAndWrenchEventsMatchRunLoop(testCase)
            % Position step, two overlapping wrench events on top of a constant wrench, factors 1.1.
            cfg = modelAirStartTest.air(3);
            cfg.position_control = true;
            cfg.position_sp_times_s = [0 0.5];
            cfg.position_sp = [0 1; 0 0; -10 -10.5];
            cfg.yaw_sp = 0.1;
            cfg.mass_factor = 1.1;
            cfg.inertia_factor = 1.1;
            cfg.external_wrench = struct("force_frd_n", [0; 0.2; 0], "torque_frd_nm", zeros(3, 1));
            cfg.external_wrench_events = [ ...
                struct("start_s", 1, "duration_s", 0.2, "force_frd_n", [1; 0; -1], "torque_frd_nm", [0.1; 0; 0]), ...
                struct("start_s", 1.10025, "duration_s", 0.05, "force_frd_n", [0; 2; 0], "torque_frd_nm", [0; 0; 0.05])];
            [a, b] = testCase.verifyAirRun("position timeline and events 3 s", cfg);
            testCase.verifyGreaterThan(a.state(end, 1), 0.5, "the step north is flown");
            % The logged ExternalWrench holds each event from start_s up to, not including, start_s + duration_s.
            wrench = b.signals.external_wrench;
            step = round(seconds(wrench.Time) / 0.00025);
            first = step >= 4000 & step < 4800;
            second = step >= 4401 & step < 4601;
            testCase.verifyEqual(numel(step), 12001);
            testCase.verifyEqual(wrench.force_frd_n, [0 0.2 0] + first * [1 0 -1] + second * [0 2 0]);
            testCase.verifyEqual(wrench.torque_frd_nm, first * [0.1 0 0] + second * [0 0 0.05]);
        end

        function setpointFunctionsGenerate(testCase)
            % MEX of both timeline functions against MATLAB, on and around the step at 0.5 s.
            [licensed, why] = coder_license("matlab");
            testCase.assumeTrue(licensed, why);
            folder = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture).Folder;
            testCase.applyFixture(matlab.unittest.fixtures.CurrentFolderFixture(folder));
            cfg = modelAirStartTest.air(2);
            cfg.attitude_sp_times_s = [0 0.5];
            cfg.attitude_sp_q = [[1; 0; 0; 0], frames.quatFromRotationVector([0.17; 0; 0])];
            [~, ~, ~, tunable] = models.firstFlightSetup(cfg);
            air = tunable.air;
            air.position_sp_times_s = [0 0.5];
            air.position_sp = [0 1; 0 2; -10 -11];
            codegen("-config:mex", "models.airTrajectory", "-args", {uint64(0), air}, "-o", "trajectoryMex");
            codegen("-config:mex", "models.airAttitude", "-args", {uint64(0), air}, "-o", "attitudeMex");
            testCase.addTeardown(@() clear("trajectoryMex", "attitudeMex"));
            column = [1 1 2 2];
            t = uint64([0 480000 500000 2000000]);
            for k = 1:4
                [trajectory, hold, armed, off, done, mode] = trajectoryMex(t(k), air);
                [expected, expectedHold, expectedArmed, expectedOff, expectedDone, expectedMode] = models.airTrajectory(t(k), air);
                testCase.verifyEqual(trajectory, expected);
                testCase.verifyEqual(armed, expectedArmed);
                testCase.verifyEqual({hold, off, done, mode}, {expectedHold, expectedOff, expectedDone, expectedMode});
                testCase.verifyFalse(mode.attitude);
                testCase.verifyEqual(trajectory.position, air.position_sp(:, column(k)));
                attitude = attitudeMex(t(k), air);
                testCase.verifyEqual(attitude, models.airAttitude(t(k), air));
                testCase.verifyEqual(attitude.q_d, air.attitude_sp_q(:, column(k)));
            end
        end

        function anotherDurationKeepsTheCompiledParameters(testCase)
            % p is inlined, so a p that differs only in the duration would compile the model again (issue #197).
            short = modelAirStartTest.air(0.1);
            long = modelAirStartTest.air(0.2);
            [inShort, pShort] = flight_input(short);
            [inLong, pLong] = flight_input(long);
            given = @(in) in.Variables(string({in.Variables.Name}) == "p").Value;
            testCase.verifyEqual(given(inShort), given(inLong));
            [~, ~, nominal] = models.firstFlightSetup();
            testCase.verifyEqual(given(inShort).n_steps, round(nominal.duration_s / pShort.dt0), "as in the model workspace");
            testCase.verifyEqual([pShort.n_steps, pLong.n_steps], [400 800], "the caller gets the real duration");
            testCase.verifyEqual(sim(inShort).logsout.get("x_k").Values.Time(end), 0.1, "AbsTol", 1e-9);
            testCase.verifyEqual(sim(inLong).logsout.get("x_k").Values.Time(end), 0.2, "AbsTol", 1e-9);
            heavier = short;
            heavier.mass_factor = 1.1;
            testCase.verifyNotEqual(given(flight_input(heavier)), given(inShort), "every other value still reaches the model");
        end

        function configsTheModelCannotRunAreRejected(testCase)
            cfg = modelAirStartTest.air(0.1);
            cfg.attitude_sp_times_s = [0 0.05];   % between two 50 Hz ticks: the model would step late
            cfg.attitude_sp_q = repmat([1; 0; 0; 0], 1, 2);
            testCase.verifyError(@() run_flight(cfg), "run_flight:config");
            cfg = modelAirStartTest.air(0.1);
            cfg.attitude_control = false;
            testCase.verifyError(@() run_flight(cfg), "run_flight:config");
        end
    end

    methods (Access = private)
        function [a, b] = verifyAirRun(testCase, name, cfg)
            [a, ev] = run_loop(cfg);
            b = run_flight(cfg);
            modelEquivalenceTest.verifySplit(testCase, name, a, ev, b, false, [3e-7, 3e-7]);
            s = b.signals;
            testCase.verifyTrue(all(s.actuator_armed.armed), "armed from the start");
            testCase.verifyFalse(any([s.vehicle_land_detected.landed; s.vehicle_land_detected.ground_contact; s.rate_landed.Data; ...
                s.in_contact.Data]), "in flight all the time");
            testCase.verifyEqual(unique(s.takeoff_status.takeoff_state), uint8(5), "takeoff state flight");
        end
    end

    methods (Static, Access = private)
        function cfg = air(duration)
            % Level at rest 10 m up, rotors at the exact nominal hover speed, attitude loop closed.
            cfg = struct("duration_s", duration, "profile", "x500_corrected", ...
                "initial_state", [0; 0; -10; 0; 0; 0; 1; 0; 0; 0; 0; 0; 0], "attitude_control", true, ...
                "thrust_sp", [0; 0; -loopAttitudeStepTest.hoverThrust("x500_corrected")]);
        end
    end
end
