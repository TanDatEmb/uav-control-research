classdef ctrlGotoTest < matlab.unittest.TestCase
    % ctrl.gotoStep (issue #319) against the PX4 v1.18.0 smoothers.

    properties (Constant)
        Dt = 0.02;   % s
    end

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            for folder = ["src", "config/ctrl"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
        end
    end

    methods (Static)
        function lpos = vehicle(k, x, v, a, heading)
            lpos = struct("timestamp", uint64(k * 20000), "x", x(1), "y", x(2), "z", x(3), "vx", v(1), "vy", v(2), "vz", v(3), ...
                "ax", a(1), "ay", a(2), "az", a(3), "heading", heading);
        end

        function [log, sp] = fly(n, start, goalOf, p)
            % The vehicle closes 5 % of its distance to the setpoint per step, as in the C++ program of the fixture.
            s = ctrl.gotoStepInit();
            x = start.x;
            log = zeros(n, 11);
            for k = 0:n - 1
                [goal, yaw] = goalOf(k);
                [sp, s] = ctrl.gotoStep(ctrlGotoTest.vehicle(k, x, start.v, start.a, start.heading), goal, yaw, s, p, ctrlGotoTest.Dt);
                log(k + 1, :) = [sp.position', sp.velocity', sp.acceleration', sp.yaw, sp.yawspeed];
                x = x + 0.05 * (sp.position - x);
            end
        end

        function start = rest()
            start = struct("x", zeros(3, 1), "v", zeros(3, 1), "a", zeros(3, 1), "heading", 0);
        end

        function [goal, yaw] = goldenGoal(k)
            goal = [8; 3; -6];
            yaw = -2.8;
            if k >= 350, goal = [-2; 3; -4]; yaw = 0.5; end
            if k >= 900, goal = [-2; 40; -4]; end
        end
    end

    methods (Test)
        function matchesThePx4Code(testCase)
            % tests/fixtures/px4_goto_smoothing.csv: PositionSmoothing and HeadingSmoothing of PX4 v1.18.0 (935addf1) compiled
            % with g++ and driven as GotoControl::update does, with the parameters of px4_default_gains; every 10th of 1500
            % steps, 6 digits. The heading limits went in as radians (help ctrl.gotoStep). PX4 computes in single: 7 digits of
            % 40 m are 4e-6 m per operation, and the errors add up over the steps, so 1e-3 (m, m/s, m/s^2, rad, rad/s).
            golden = readtable(fullfile(fileparts(mfilename("fullpath")), "fixtures", "px4_goto_smoothing.csv"));
            start = struct("x", [0.3; -0.2; -2.5], "v", [0.4; -0.1; 0.2], "a", [0.5; 0; -0.3], "heading", 3);
            log = ctrlGotoTest.fly(1500, start, @ctrlGotoTest.goldenGoal, px4_default_gains().px4_default_gains);
            ours = log(golden.k + 1, :);
            theirs = golden{:, 2:end};
            gap = ours - theirs;
            gap(:, 10) = atan2(sin(gap(:, 10)), cos(gap(:, 10)));
            testCase.log(1, "largest difference per column: " + join(compose("%.1e", max(abs(gap)))));
            testCase.verifyLessThan(max(abs(gap), [], "all"), 1e-3);
        end

        function staysInsideTheLimits(testCase)
            p = px4_default_gains().px4_default_gains;
            log = ctrlGotoTest.fly(1500, ctrlGotoTest.rest(), @(~) deal([30; -12; -8], 2.5), p);
            slack = 1 + 1e-9;
            % The axes are smoothed one by one, so the speed over ground passes MPC_XY_CRUISE a little: the PX4 code gives
            % 5.00595 m/s in this case.
            testCase.verifyEqual(max(vecnorm(log(:, 4:5), 2, 2)), 5.00595, "AbsTol", 1e-4, "cruise speed");
            testCase.verifyLessThanOrEqual(max(abs(log(:, 6))), p.MPC_Z_V_AUTO_UP * slack, "climb speed");
            testCase.verifyLessThanOrEqual(max(abs(log(:, 7:8)), [], "all"), p.MPC_ACC_HOR * slack, "horizontal acceleration");
            testCase.verifyLessThanOrEqual(max(abs(log(:, 9))), p.MPC_ACC_UP_MAX * slack, "vertical acceleration");
            jerk = diff(log(:, 7:9)) / ctrlGotoTest.Dt;
            testCase.verifyLessThanOrEqual(max(abs(jerk), [], "all"), p.MPC_JERK_AUTO * (1 + 1e-6), "jerk");
            testCase.verifyLessThanOrEqual(max(abs(log(:, 11))), frames.degToRad(p.MPC_YAWRAUTO_MAX) * slack, "heading rate");
            testCase.verifyLessThanOrEqual(max(abs(diff(log(:, 11)))) / ctrlGotoTest.Dt, frames.degToRad(p.MPC_YAWRAUTO_ACC) * (1 + 1e-6), "heading acceleration");
            testCase.verifyEqual(log(end, [1:3, 10]), [30 -12 -8 2.5], "AbsTol", 0.01, "arrives");
            % down: other limits, both reached
            log = ctrlGotoTest.fly(1000, ctrlGotoTest.rest(), @(~) deal([0; 0; 15], 0), p);
            testCase.verifyEqual(max(log(:, 6)), p.MPC_Z_V_AUTO_DN, "AbsTol", 1e-3, "descent speed");
            p.MPC_ACC_DOWN_MAX = 1;
            log = ctrlGotoTest.fly(1000, ctrlGotoTest.rest(), @(~) deal([0; 0; 15], 0), p);
            testCase.verifyEqual(max(log(:, 9)), 1, "AbsTol", 1e-9, "downward acceleration");
        end

        function restartsWithoutMemory(testCase)
            % s.active = false in the middle of a way: the next way is the one of a new state.
            p = px4_default_gains().px4_default_gains;
            s = ctrl.gotoStepInit();
            lpos = ctrlGotoTest.vehicle(0, [1; 2; -3], [0.5; 0; 0], zeros(3, 1), 0.4);
            for k = 0:40, [~, s] = ctrl.gotoStep(lpos, [20; 5; -9], 2, s, p, 0.02); end
            s.active = false;
            [again, after] = ctrl.gotoStep(lpos, [-5; 0; 0], -1, s, p, 0.02);
            [fresh, new] = ctrl.gotoStep(lpos, [-5; 0; 0], -1, ctrl.gotoStepInit(), p, 0.02);
            testCase.verifyEqual({again, after}, {fresh, new});
        end

        function waitsForTheVehicle(testCase)
            % A vehicle that does not move: the way stops at most MPC_XY_ERR_MAX ahead of it.
            p = px4_default_gains().px4_default_gains;
            s = ctrl.gotoStepInit();
            for k = 0:1000
                [sp, s] = ctrl.gotoStep(ctrlGotoTest.vehicle(k, zeros(3, 1), zeros(3, 1), zeros(3, 1), 0), [20; 0; 0], 0, s, p, 0.02);
            end
            testCase.verifyLessThanOrEqual(norm(sp.position(1:2)), p.MPC_XY_ERR_MAX + 1e-9);
            testCase.verifyGreaterThan(norm(sp.position(1:2)), 0.5);
        end

        function badInputsAreRejected(testCase)
            p = px4_default_gains().px4_default_gains;
            lpos = ctrlGotoTest.vehicle(0, zeros(3, 1), zeros(3, 1), zeros(3, 1), 0);
            s = ctrl.gotoStepInit();
            testCase.verifyError(@() ctrl.gotoStep(lpos, [1; NaN; 0], 0, s, p, 0.02), "ctrl:input");
            testCase.verifyError(@() ctrl.gotoStep(lpos, [1; 0; 0], NaN, s, p, 0.02), "ctrl:input");
            p.MPC_JERK_AUTO = 0;
            testCase.verifyError(@() ctrl.gotoStep(lpos, [1; 0; 0], 0, s, p, 0.02), "ctrl:params");
        end
    end
end
