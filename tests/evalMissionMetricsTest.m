classdef evalMissionMetricsTest < matlab.unittest.TestCase
    % eval.missionMetrics on made-up logs with known answers (issue #319), 1 kHz.

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, "src")));
        end
    end

    methods (Static)
        function s = segment(start, measure, varargin)
            s = struct("start_s", start, "position_m", NaN(3, 1), "velocity_m_s", NaN(3, 1), "acceleration_m_s2", NaN(3, 1), ...
                "yaw_rad", 0, "origin", "home", "shaped", false, "attitude_rad", NaN(3, 1), "thrust", NaN, "measure", measure);
            for k = 1:2:numel(varargin), s.(varargin{k}) = varargin{k + 1}; end
        end

        function [log, t] = still(duration)
            t = (0:0.001:duration)';
            log = struct("time_s", t, "state", [repmat([3 4 -5 0 0 0 1 0 0 0], numel(t), 1), zeros(numel(t), 3)]);
        end

        function y = ramp(t, start, rise)
            y = min(max((t - start) / rise, 0), 1);
        end
    end

    methods (Test)
        function everyQuantity(testCase)
            seg = @evalMissionMetricsTest.segment;
            ramp = @evalMissionMetricsTest.ramp;
            [log, t] = evalMissionMetricsTest.still(26);
            mission.segments = [seg(0, 0, "position_m", [0; 0; 0]), ...
                seg(1, 1, "position_m", [-2; 0; 0]), ...                             % from 3 to 1, ends at 0.9: 5 % too far
                seg(6, 2, "position_m", [0; 0.5; 0], "origin", "here"), ...           % from 4 to 4.5
                seg(11, 3, "velocity_m_s", [0; 0; -1]), ...
                seg(16, 1, "attitude_rad", [-0.2; 0; 0], "thrust", 0.5), ...
                seg(21, 2, "acceleration_m_s2", [0; 1.5; 0])];
            log.state(:, 1) = 3 - 2.1 * ramp(t, 1, 1);
            log.state(:, 2) = 4 + 0.5 * ramp(t, 6, 0.5);
            log.state(:, 6) = -ramp(t, 11, 2);
            roll = -0.2 * ramp(t, 16, 0.4);
            log.state(:, 7:8) = [cos(roll / 2), sin(roll / 2)];
            log.state(:, 5) = 1.5 * max(t - 21, 0);
            m = eval.missionMetrics(mission, log);
            testCase.verifyEqual([m.segment], 2:6);
            testCase.verifyEqual([m.quantity], ["position", "position", "velocity", "attitude", "acceleration"]);
            testCase.verifyEqual([m.axis], [1 2 3 1 2]);
            testCase.verifyEqual([m.step], [-2 0.5 -1 -0.2 1.5], "AbsTol", 1e-9);
            testCase.verifyEqual([m.rise_s], [0.8 0.4 1.6 0.32 0.008], "AbsTol", 0.0021);
            testCase.verifyEqual([m.settle_s], [0.98 0.49 1.96 0.392 0.01], "AbsTol", 0.0021);
            testCase.verifyEqual([m.overshoot_pct], zeros(1, 5), "AbsTol", 1e-6);
            testCase.verifyEqual([m.error_pct], [5 0 0 0 0], "AbsTol", 1e-6);
        end

        function accelerationStepAfterAnother(testCase)
            % From -1 to 1 m/s^2: the samples across the step belong to neither side of it.
            seg = @evalMissionMetricsTest.segment;
            [log, t] = evalMissionMetricsTest.still(6);
            mission.segments = [seg(0, 0, "acceleration_m_s2", -ones(3, 1)), seg(3, 1, "acceleration_m_s2", ones(3, 1))];
            log.state(:, 4) = -t + 2 * max(t - 3, 0);
            m = eval.missionMetrics(mission, log);
            testCase.verifyEqual([m.step, m.error_pct], [2 0], "AbsTol", 1e-9);
        end

        function noStepIsAnError(testCase)
            log = evalMissionMetricsTest.still(5);
            mission.segments = evalMissionMetricsTest.segment(0, 1, "position_m", zeros(3, 1));
            testCase.verifyError(@() eval.missionMetrics(mission, log), "eval:input");
        end
    end
end
