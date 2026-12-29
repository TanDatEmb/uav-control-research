classdef loopMotorTiltTest < matlab.unittest.TestCase
    % cfg.motor_tilt_deg and cfg.motor_tilt_error_deg in models.loopSetup and tools/run_loop.m (issue #359). The model:
    % modelEquivalenceTest/modelMatchesRunLoopWithTiltedMotors.

    properties (TestParameter)
        bad = struct("below", {{-0.1, 0}}, "above", {{5.1, 0}}, "notFinite", {{NaN, 0}}, "three", {{[1 1 1], 0}}, ...
            "column", {{[1; 1; 1; 1], 0}}, "oneOfFour", {{[3 3 6 3], 0}}, "text", {{"3", 0}}, "error", {{0, 5.1}}, "errorBelow", {{0, -5.1}}, ...
            "errorNotFinite", {{0, Inf}});
    end

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            for folder = ["src", "tools", "tests", "config", "config/vehicle", "config/alloc", "config/ctrl", "config/estimator", ...
                    "config/profiles", "config/env", "config/power"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
        end
    end

    methods (Test)
        function zeroTiltIsTheDefault(testCase)
            cfg = loopMotorTiltTest.yawRate(0.1);
            [p, ic, ~, k] = models.loopSetup(cfg);
            absent = run_loop(cfg);
            cfg.motor_tilt_deg = zeros(1, 4);
            cfg.motor_tilt_error_deg = 0;
            [p0, ic0, ~, k0] = models.loopSetup(cfg);
            testCase.verifyTrue(isequaln({p, ic, k}, {p0, ic0, k0}));
            testCase.verifyEqual(num2hex(p.M(:)), num2hex(p0.M(:)));
            testCase.verifyTrue(isequaln(absent, run_loop(cfg)), "the same flight, bit for bit");
            a = p.alloc;
            declared = [a.CA_ROTOR0_AX, a.CA_ROTOR1_AX, a.CA_ROTOR2_AX, a.CA_ROTOR3_AX; ...
                a.CA_ROTOR0_AY, a.CA_ROTOR1_AY, a.CA_ROTOR2_AY, a.CA_ROTOR3_AY; ...
                a.CA_ROTOR0_AZ, a.CA_ROTOR1_AZ, a.CA_ROTOR2_AZ, a.CA_ROTOR3_AZ];
            testCase.verifyEqual(num2hex(declared(:)), num2hex(reshape(repmat([0; 0; -1], 1, 4), [], 1)), "allocator");
            for i = 1:4
                testCase.verifyEqual(num2hex(p.rotor(i).axis_frd), num2hex([0; 0; -1]), "upright, no negative zero");
            end
        end

        function onlyThePlantKnowsTheMountingError(testCase)
            % Rotor 0, front right, counter-clockwise: the thrust axis leans back and right, square to the arm.
            cfg = loopMotorTiltTest.yawRate(0.1);
            cfg.motor_tilt_deg = [3 2 3 1];
            exact = models.loopSetup(cfg);
            cfg.motor_tilt_error_deg = [0.5 0 0 0];
            p = models.loopSetup(cfg);
            lean = @(d) [-sind(d) / sqrt(2); sind(d) / sqrt(2); -cosd(d)];
            testCase.verifyEqual(p.rotor(1).axis_frd, lean(3.5), "AbsTol", 1e-15);
            testCase.verifyEqual([p.alloc.CA_ROTOR0_AX; p.alloc.CA_ROTOR0_AY; p.alloc.CA_ROTOR0_AZ], lean(3), "AbsTol", 1e-15);
            testCase.verifyEqual(p.rotor(2:4), exact.rotor(2:4));
            testCase.verifyEqual(p.alloc, exact.alloc);
            testCase.verifyEqual(p.M, exact.M);
        end

        function theMixerMatchesTheTiltedPlant(testCase)
            % The hub forces of the plant, for motor commands from the mixer: each axis moves alone, also at unequal angles.
            cfg = loopMotorTiltTest.yawRate(0.1);
            upright = models.loopSetup(cfg);
            cfg.motor_tilt_deg = [3 2 3 1];
            [p, ic] = models.loopSetup(cfg);
            km = [0.016 0.016 -0.016 -0.016];   % m, yaw torque per N of thrust, config/vehicle
            B = zeros(4);
            for i = 1:4
                a = p.rotor(i).axis_frd;
                B(:, i) = [cross(p.rotor(i).position_frd_m, a) - km(i) * a; a(3)];
            end
            moved = B * p.M(:, [1 2 3 6]);
            testCase.verifyLessThan(max(abs(moved - diag(diag(moved))), [], "all"), 1e-12);
            testCase.verifyGreaterThan(min(abs(diag(moved))), 0.01);
            coupled = B * upright.M(:, [1 2 3 6]);
            testCase.verifyGreaterThan(max(abs(coupled - diag(diag(coupled))), [], "all"), 1e-3, "an upright mixer would couple");
            testCase.verifyGreaterThan(max(ic.control(1:4)) - min(ic.control(1:4)), 0.01, "unequal hover commands at t = 0");
        end

        function wrongAnglesAreRefused(testCase, bad)
            cfg = loopMotorTiltTest.yawRate(0.1);
            cfg.motor_tilt_deg = bad{1};
            cfg.motor_tilt_error_deg = bad{2};
            testCase.verifyError(@() models.loopSetup(cfg), "loop:config");
        end

        function theSuggestedGainKeepsTheYawResponse(testCase)
            % Yaw rate step of 0.1 rad/s in the air. With the gain unchanged the tilted motors turn the body faster; with the
            % suggested gain the yaw rate differs from the upright one by less than a tenth of that.
            cfg = loopMotorTiltTest.yawRate(0.3);
            upright = run_loop(cfg);
            cfg.motor_tilt_deg = 3;
            fast = run_loop(cfg);
            [p, ~, ~, k] = models.loopSetup(cfg);
            cfg.gains = struct("MC_YAWRATE_K", alloc.yawGainForTilt(p.alloc) * k.gains.MC_YAWRATE_K);
            scaled = run_loop(cfg);
            difference = @(log) max(abs(log.state(:, 13) - upright.state(:, 13)));
            testCase.verifyGreaterThan(fast.state(end, 13), upright.state(end, 13));
            testCase.verifyLessThan(difference(scaled), 0.1 * difference(fast));
        end
    end

    methods (Static)
        function cfg = yawRate(duration)
            % In the air with the rate loop alone, 10 m above the ground.
            cfg = struct("duration_s", duration, "initial_state", [0; 0; -10; zeros(3, 1); 1; zeros(6, 1)], ...
                "thrust_sp", [0; 0; -0.5963], "rates_sp_rad_s", [0; 0; 0.1]);
        end
    end
end
