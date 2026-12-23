classdef loopFirstFlightTest < matlab.unittest.TestCase
    % The whole first-flight scenario in the closed loop (issue #55, tools/run_loop.m with flight_sequence): x500_corrected
    % resting on the ground, disarmed. Prediction: rampup at 1.5 s, takeoff detected 2.24 s, flight 4.5 s, first contact
    % 36.30 s at 0.71 m/s, landed 39.34 s, disarm 41.34 s (one tick more here: the sequencer reads the land detector from
    % the previous tick). No performance gates here (issue #57); the measured values are logged.

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            for folder = ["src", "tools", "config", "config/vehicle", "config/alloc", "config/ctrl", "config/estimator", ...
                    "config/profiles", "config/env", "config/power"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
        end
    end

    methods (Test)
        function firstFlightTakesOffLandsAndDisarms(testCase)
            cfg = loopFirstFlightTest.config();
            log = sharedFlight.loop(cfg);
            t = log.time_s;
            state = double(log.takeoff_state);
            z = log.state(:, 3);
            homeZ = cfg.initial_state(3);

            rampup = find(state == 4, 1);
            flight = find(state == 5, 1);
            takeoff = find(log.armed & ~log.landed, 1);
            disarm = find(~log.armed & t > t(flight), 1);
            contact = find(log.in_contact & t > t(flight), 1);
            landed = find(log.landed & t > t(flight), 1);
            testCase.log(1, sprintf("rampup %.3f s, takeoff detected %.3f s, flight %.3f s, first contact %.3f s at " ...
                + "%.3f m/s, landed %.3f s, disarm %.3f s, max height %.3f m, end z - home %.4f m", ...
                t(rampup), t(takeoff), t(flight), t(contact), log.state(contact - 1, 6), t(landed), t(disarm), ...
                homeZ - min(z), z(end) - homeZ));

            testCase.verifyEqual(state([true; diff(state) ~= 0])', [1 2 4 5 3 1], "takeoff state sequence");
            testCase.verifyGreaterThan(t(takeoff), t(rampup), "no takeoff detected before the rampup");
            testCase.verifyGreaterThan(t(landed), t(contact), "landed after the first contact");
            testCase.verifyGreaterThan(homeZ - min(z), 2.5, "it flew");
            testCase.verifyFalse(log.armed(end), "ends disarmed");
            testCase.verifyLessThan(abs(z(end) - homeZ), 0.05, "ends on the ground");
            testCase.verifyEqual(log.motor_cmd_rad_s(end, :), zeros(1, 4), "rotors stopped");
        end

        function flightSequenceNeedsPositionControl(testCase)
            cfg = loopFirstFlightTest.config();
            cfg.position_control = false;
            testCase.verifyError(@() run_loop(cfg), "loop:config");
        end
    end

    methods (Static, Access = private)
        function cfg = config()
            sc = scenario_first_flight().scenario_first_flight;
            x0 = plant.groundRestState(rigid_body_params().rigid_body_params, ground_contact_params().ground_contact_params);
            cfg = struct("duration_s", sc.duration_s, "profile", "x500_corrected", "initial_state", x0, ...
                "thrust_sp", zeros(3, 1), "attitude_control", true, "position_control", true, "flight_sequence", sc);
        end
    end
end
