classdef ctrlSequencerTest < matlab.unittest.TestCase
    % Flight sequencer (issue #55): ctrl.flightSequencer and flightSequencerInit, the commander stand-in and the offboard
    % setpoints of the first-flight scenario (config/scenario_first_flight.m). Ticks are at t_us = k 20000 since sim
    % start. Home is the local position of the first call: (1, 2, -0.1) here.

    properties (Constant)
        Home = [1; 2; -0.1];
    end

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            for folder = ["src", "config", "config/ctrl"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
        end
    end

    methods (Test)
        function scenarioValues(testCase)
            sc = scenario_first_flight().scenario_first_flight;
            testCase.verifyEqual([sc.arm_time_s sc.duration_s], [0.5 45]);
            testCase.verifyEqual(sc.land_speed_m_s, 0.7);
            testCase.verifyEqual(sc.land_speed_m_s, px4_default_gains().px4_default_gains.MPC_LAND_SPEED);
        end

        function sequencerArmsAtArmTime(testCase)
            s = ctrlSequencerTest.init();
            for k = 0:24
                [~, armed, s] = ctrlSequencerTest.step(s, k);
                testCase.verifyFalse(armed.armed, "k = " + k);
            end
            [~, armed] = ctrlSequencerTest.step(s, 25);
            testCase.verifyEqual([armed.armed armed.lockdown armed.kill], [true false false]);
            testCase.verifyEqual(armed.timestamp, uint64(500000));
        end

        function sequencerSetpointsPerPhase(testCase)
            h = ctrlSequencerTest.Home;
            s = ctrlSequencerTest.init();
            phases = {[0 749], h + [0; 0; -2.5]; [750 1249], h + [2; 0; -2.5]; [1250 1599], h + [2; 0; -3]};
            for i = 1:size(phases, 1)
                for k = phases{i, 1}
                    [sp, ~, s] = ctrlSequencerTest.step(s, k);
                    testCase.verifyEqual(sp.position, phases{i, 2}, "AbsTol", 1e-12, "k = " + k);
                    testCase.verifyEqual(sp.velocity, NaN(3, 1));
                    testCase.verifyEqual(sp.acceleration, NaN(3, 1));
                    testCase.verifyEqual([sp.yaw sp.yawspeed], [0 NaN]);
                    testCase.verifyEqual(sp.timestamp, uint64(k * 20000));
                end
            end
            for k = [1600 2250]
                [sp, ~, s] = ctrlSequencerTest.step(s, k);
                testCase.verifyEqual(sp.position, [h(1) + 2; h(2); NaN], "AbsTol", 1e-12, "land, k = " + k);
                testCase.verifyEqual(sp.velocity, [NaN; NaN; 0.7], "land, k = " + k);
                testCase.verifyEqual(sp.acceleration, NaN(3, 1));
            end
        end

        function homeLatchedOnFirstStep(testCase)
            s = ctrlSequencerTest.init();
            [~, ~, s] = ctrlSequencerTest.step(s, 0, "Position", [5; -3; -0.2]);
            sp = ctrlSequencerTest.step(s, 1, "Position", [9; 9; -9]);
            testCase.verifyEqual(sp.position, [5; -3; -2.7], "AbsTol", 1e-12);
        end

        function disarmsTwoSecondsAfterLanded(testCase)
            s = ctrlSequencerTest.flying();
            for k = 100:199
                [~, armed, s] = ctrlSequencerTest.step(s, k, "Landed", true);
                testCase.verifyTrue(armed.armed, "k = " + k);
            end
            [~, armed] = ctrlSequencerTest.step(s, 200, "Landed", true);
            testCase.verifyFalse(armed.armed, "landed from k 100, disarm at k 200");
        end

        function aBounceRestartsTheDisarmTime(testCase)
            s = ctrlSequencerTest.flying();
            for k = 100:149
                [~, ~, s] = ctrlSequencerTest.step(s, k, "Landed", true);
            end
            [~, ~, s] = ctrlSequencerTest.step(s, 150, "Landed", false);
            for k = 151:250
                [~, armed, s] = ctrlSequencerTest.step(s, k, "Landed", true);
                testCase.verifyTrue(armed.armed, "k = " + k);
            end
            [~, armed] = ctrlSequencerTest.step(s, 251, "Landed", true);
            testCase.verifyFalse(armed.armed);
        end

        function noDisarmBeforeTakeoff(testCase)
            s = ctrlSequencerTest.init();
            for k = 0:600
                [~, armed, s] = ctrlSequencerTest.step(s, k, "Landed", true);
            end
            testCase.verifyTrue(armed.armed);
            % leaving the ground before arming is no takeoff either
            s = ctrlSequencerTest.init();
            [~, ~, s] = ctrlSequencerTest.step(s, 0, "Landed", true);
            [~, ~, s] = ctrlSequencerTest.step(s, 1, "Landed", false);
            for k = 2:600
                [~, armed, s] = ctrlSequencerTest.step(s, k, "Landed", true);
            end
            testCase.verifyTrue(armed.armed);
        end

        function neverRearms(testCase)
            s = ctrlSequencerTest.flying();
            for k = 100:200
                [~, armed, s] = ctrlSequencerTest.step(s, k, "Landed", true);
            end
            testCase.verifyFalse(armed.armed);
            for k = 201:600
                [~, armed, s] = ctrlSequencerTest.step(s, k, "Landed", k < 300);
                testCase.verifyFalse(armed.armed, "k = " + k);
            end
        end

        function badInputsAreRejected(testCase)
            s = ctrlSequencerTest.init();
            testCase.verifyError(@() ctrlSequencerTest.step(s, 0, "Landed", 1), "ctrl:input");
            testCase.verifyError(@() ctrl.flightSequencerInit(struct(), scenario_first_flight().scenario_first_flight), ...
                "ctrl:params");
            sc = rmfield(scenario_first_flight().scenario_first_flight, "arm_time_s");
            testCase.verifyError(@() ctrl.flightSequencerInit(struct("COM_DISARM_LAND", 2), sc), "ctrl:params");
        end
    end

    methods (Static, Access = private)
        function s = init()
            s = ctrl.flightSequencerInit(struct("COM_DISARM_LAND", 2), scenario_first_flight().scenario_first_flight);
        end

        function [sp, armed, s] = step(s, k, varargin)
            o = struct("Landed", true, "Position", ctrlSequencerTest.Home);
            for i = 1:2:numel(varargin)
                assert(isfield(o, varargin{i}), "unknown option %s", varargin{i});
                o.(varargin{i}) = varargin{i + 1};
            end
            t = uint64(k * 20000);
            lpos = struct("timestamp", t, "x", o.Position(1), "y", o.Position(2), "z", o.Position(3));
            [sp, armed, s] = ctrl.flightSequencer(lpos, struct("landed", o.Landed), s, struct("COM_DISARM_LAND", 2), ...
                scenario_first_flight().scenario_first_flight);
        end

        function s = flying()
            % armed on the ground up to k 49, then in the air up to k 99
            s = ctrlSequencerTest.init();
            for k = 0:99
                [~, ~, s] = ctrlSequencerTest.step(s, k, "Landed", k < 50);
            end
        end
    end
end
