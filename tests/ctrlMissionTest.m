classdef ctrlMissionTest < matlab.unittest.TestCase
    % ctrl.missionTable and ctrl.missionSetpoint (issue #319). Ticks at t_us = k 20000; home is the position of the first call.

    properties (Constant)
        Home = [1; 2; -0.1];
    end

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            for folder = ["src", "config", "config/ctrl", "config/scenario"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
        end
    end

    methods (Static)
        function s = segment(start, varargin)
            s = struct("start_s", start, "position_m", NaN(3, 1), "velocity_m_s", NaN(3, 1), "acceleration_m_s2", NaN(3, 1), ...
                "yaw_rad", 0, "origin", "home", "shaped", false, "attitude_rad", NaN(3, 1), "thrust", NaN);
            for k = 1:2:numel(varargin), s.(varargin{k}) = varargin{k + 1}; end
        end

        function m = mission()
            seg = @ctrlMissionTest.segment;
            m = ctrl.missionTable(0.5, [seg(0, "position_m", [0; 0; -5]), ...
                seg(2, "position_m", [NaN; NaN; -5], "velocity_m_s", [0; 1; NaN], "yaw_rad", 0.3), ...
                seg(3, "attitude_rad", [0.1; 0; 0], "thrust", 0.6), ...
                seg(4, "position_m", zeros(3, 1), "origin", "here"), ...
                seg(5, "position_m", [NaN; NaN; -5], "acceleration_m_s2", [1; 0; NaN]), ...
                seg(6, "position_m", [4; 0; -5], "shaped", true)]);
        end

        function lpos = vehicle(k)
            x = ctrlMissionTest.Home + 0.01 * k * [1; -1; -2];
            lpos = struct("timestamp", uint64(k * 20000), "x", x(1), "y", x(2), "z", x(3), "vx", 0.5, "vy", -0.5, "vz", -1, ...
                "ax", 0, "ay", 0, "az", 0, "heading", 0);
        end

        function out = play(m, n, landed)
            p = px4_default_gains().px4_default_gains;
            s = ctrl.missionSetpointInit(p);
            for k = n:-1:1, out(k) = struct("traj", [], "att", [], "mode", [], "armed", false); end
            for k = 0:n - 1
                [t, a, o, armed, s] = ctrl.missionSetpoint(ctrlMissionTest.vehicle(k), struct("landed", landed(k)), s, p, m, 0.02);
                out(k + 1) = struct("traj", t, "att", a, "mode", o, "armed", armed.armed);
            end
        end
    end

    methods (Test)
        function rawSetpointsStepExactly(testCase)
            home = ctrlMissionTest.Home;
            out = ctrlMissionTest.play(ctrlMissionTest.mission(), 350, @(k) k < 60);
            x = @(k) [ctrlMissionTest.vehicle(k).x; ctrlMissionTest.vehicle(k).y; ctrlMissionTest.vehicle(k).z];
            none = NaN(3, 1);
            % first tick, last tick, position, velocity, acceleration, yaw
            expected = {0, 99, home + [0; 0; -5], none, none, 0; ...
                100, 149, [NaN; NaN; home(3) - 5], [0; 1; NaN], none, 0.3; ...
                150, 199, none, none, none, NaN; ...
                200, 249, x(200), none, none, 0; ...
                250, 299, [NaN; NaN; home(3) - 5], none, [1; 0; NaN], 0};
            for i = 1:height(expected)
                for k = [expected{i, 1:2}]
                    sp = out(k + 1).traj;
                    testCase.verifyEqual({sp.position, sp.velocity, sp.acceleration, sp.yaw, sp.yawspeed}, ...
                        [expected(i, 3:6), {NaN}], "k = " + k);
                    testCase.verifyEqual(sp.timestamp, uint64(k * 20000));
                end
            end
        end

        function modeSaysWhatIsSet(testCase)
            out = ctrlMissionTest.play(ctrlMissionTest.mission(), 350, @(k) k < 60);
            expected = logical([1 0 0 0; 1 1 0 0; 0 0 0 1; 1 0 0 0; 1 0 1 0; 1 1 1 0]);
            for i = 1:6
                k = [0 100 150 200 250 300];
                o = out(k(i) + 1).mode;
                testCase.verifyEqual([o.position o.velocity o.acceleration o.attitude], expected(i, :), "segment " + i);
            end
        end

        function attitudeSegmentGivesAttitudeAndThrust(testCase)
            out = ctrlMissionTest.play(ctrlMissionTest.mission(), 200, @(k) k < 60);
            testCase.verifyEqual(out(151).att.q_d, [cos(0.05); sin(0.05); 0; 0], "AbsTol", 1e-15);
            testCase.verifyEqual(out(151).att.thrust_body, [0; 0; -0.6]);
            testCase.verifyEqual(out(150).att.thrust_body, zeros(3, 1));
        end

        function shapedSegmentStartsAtTheVehicle(testCase)
            out = ctrlMissionTest.play(ctrlMissionTest.mission(), 302, @(k) k < 60);
            lpos = ctrlMissionTest.vehicle(300);
            s = ctrl.gotoStepInit();
            p = px4_default_gains().px4_default_gains;
            goal = ctrlMissionTest.Home + [4; 0; -5];
            [first, s] = ctrl.gotoStep(lpos, goal, 0, s, p, 0.02);
            second = ctrl.gotoStep(ctrlMissionTest.vehicle(301), goal, 0, s, p, 0.02);
            testCase.verifyEqual(out(301).traj, first);
            testCase.verifyEqual(out(302).traj, second);
            testCase.verifyLessThan(norm(first.position - [lpos.x; lpos.y; lpos.z]), 0.05, "no jump");
        end

        function armsAsTheFlightSequencer(testCase)
            % Same land detector: up at 1.2 s, a touch at 4 s for 1 s, landed from 8 s: disarm 2 s later.
            sc = scenario_first_flight().scenario_first_flight;
            p = px4_default_gains().px4_default_gains;
            landed = @(k) k < 60 || (k >= 200 && k < 250) || k >= 400;
            out = ctrlMissionTest.play(ctrlMissionTest.mission(), 600, landed);
            s = ctrl.flightSequencerInit(p, sc);
            expected = false(1, 600);
            for k = 0:599
                [~, armed, s] = ctrl.flightSequencer(ctrlMissionTest.vehicle(k), struct("landed", landed(k)), s, p, sc);
                expected(k + 1) = armed.armed;
            end
            testCase.verifyEqual([out.armed], expected);
            testCase.verifyEqual([find(expected, 1), find(expected, 1, "last")], [26, 500]);
        end

        function exampleMissionIsValid(testCase)
            mission = mission_step_responses();
            m = ctrl.missionTable(mission.arm_time_s, mission.segments);
            testCase.verifyEqual(sum(m.attitude_on), 2);
            testCase.verifyEqual(sum(m.shaped), 1);
            for name = string(fieldnames(m))'
                testCase.verifyTrue(all(isfinite(double(m.(name))), "all"), name + " is a tunable parameter: no NaN");
            end
        end

        function turnMissionSmoothsBothTurns(testCase)
            mission = mission_turns();
            m = ctrl.missionTable(mission.arm_time_s, mission.segments);
            testCase.verifyEqual(m.shaped, [false true true false]);
            testCase.verifyEqual(diff(m.yaw_rad), frames.degToRad([90 -179.9 0]), "AbsTol", 1e-12);
        end

        function badMissionsAreRejected(testCase)
            seg = @ctrlMissionTest.segment;
            up = seg(0, "position_m", [0; 0; -5]);
            tilt = {"attitude_rad", [0.1; 0; 0], "thrust", 0.6};
            bad = {seg(1, "position_m", [0; 0; -5]), [up, up], seg(0), seg(0, tilt{:}), ...
                [up, seg(1, "attitude_rad", [0.1; 0; 0])], [up, seg(1, tilt{:}, "position_m", zeros(3, 1))], ...
                [up, seg(1, "position_m", [0; NaN; -5], "velocity_m_s", [NaN; 1; NaN])], ...
                [up, seg(1, "position_m", [0; 0; NaN], "velocity_m_s", [NaN; NaN; 1], "shaped", true)], ...
                [up, seg(1, "position_m", [0; 0; Inf])], [up, seg(1, "position_m", [0; 0; -5], "origin", "there")], ...
                [up, seg(1, "position_m", [0; 0; -5], "yaw_rad", NaN)], [up, seg(1, tilt{1:2}, "thrust", 1.1)]};
            for i = 1:numel(bad)
                testCase.verifyError(@() ctrl.missionTable(0.5, bad{i}), "ctrl:params", "case " + i);
            end
            testCase.verifyError(@() ctrl.missionTable(-1, up), "ctrl:params");
        end
    end
end
