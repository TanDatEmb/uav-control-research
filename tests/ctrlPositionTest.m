classdef ctrlPositionTest < matlab.unittest.TestCase
    % Position controller (issue #54): ctrl.positionControl, positionControlInit and thrustToAttitude against PX4 v1.18.0
    % PositionControl.cpp, ControlMath.cpp and the module logic of MulticopterPositionControl::Run.
    % Two parameter sets: frozen() is a literal copy of the PX4 v1.18.0 defaults (hover 0.5) for the tests that compare with
    % numbers of the issue or of an independent NumPy transcription of the PX4 C++ ("mirror", kept outside the repo);
    % params() is the effective config of x500_corrected, and behaviour tests compute their expectations from it.
    % Defaults of one call: dt 20 ms, takeoff state flight (5), in air, speed_up MPC_Z_VEL_MAX_UP, no ground contact,
    % hover_thrust MPC_THR_HOVER, vehicle at rest at the origin with heading 0, yaw setpoint 0, every other setpoint NaN.

    properties (Constant)
        G = 9.80665;   % PX4 CONSTANTS_ONE_G
    end

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            for folder = ["src", "tests", "config/ctrl", "config/vehicle", "config/alloc", "config/profiles"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
        end
    end

    methods (Test)
        function hoverAtSetpointGivesHoverThrust(testCase)
            p = ctrlPositionTest.params();
            [att, sp, valid] = ctrlPositionTest.step("SpPos", [0; 0; 0]);
            testCase.verifyTrue(valid);
            testCase.verifyEqual(att.thrust_body, [0; 0; -p.MPC_THR_HOVER], "AbsTol", 1e-12);
            testCase.verifyEqual(att.q_d, [1; 0; 0; 0], "AbsTol", 1e-12);
            testCase.verifyEqual(att.yaw_sp_move_rate, 0);
            testCase.verifyEqual(att.timestamp, uint64(1000000), "timestamp of the local position");
            testCase.verifyEqual([sp.vx; sp.vy; sp.vz], zeros(3, 1));
        end

        function positionErrorGivesVelocitySetpoint(testCase)
            p = ctrlPositionTest.params();
            [~, sp] = ctrlPositionTest.step("SpPos", [1; 0; 0]);
            testCase.verifyEqual(sp.vx, p.MPC_XY_P, "AbsTol", 1e-12);
            [att, sp, ~, s] = ctrlPositionTest.mstep("SpPos", [1; 0; 0]);
            testCase.verifyEqual(sp.acceleration(1), 1.71, "AbsTol", 1e-12);
            testCase.verifyEqual(att.thrust_body(3), -0.5075444341, "AbsTol", 1e-9);
            ctrlPositionTest.verifyQuat(testCase, att.q_d, [0.9962769247; 0; -0.0862107260; 0]);
            testCase.verifyEqual(s.vel_int(1), 0.0076, "AbsTol", 1e-12);
            testCase.verifyEqual(sp.x, 1, "position setpoint passed through");
        end

        function climbVelocityLimited(testCase)
            p = ctrlPositionTest.params();
            [~, sp] = ctrlPositionTest.step("SpPos", [0; 0; -10]);
            testCase.verifyEqual(sp.vz, -p.MPC_Z_VEL_MAX_UP, "AbsTol", 1e-12);
        end

        function descentVelocityLimited(testCase)
            p = ctrlPositionTest.params();
            [~, sp] = ctrlPositionTest.step("SpPos", [0; 0; 10]);
            testCase.verifyEqual(sp.vz, p.MPC_Z_VEL_MAX_DN, "AbsTol", 1e-12);
            [att, ~, ~, s] = ctrlPositionTest.mstep("SpPos", [0; 0; 10]);
            testCase.verifyEqual(att.thrust_body(3), -0.1940851361, "AbsTol", 1e-9);
            testCase.verifyEqual(s.vel_int(3), 0.06, "AbsTol", 1e-12);
        end

        function horizontalLimitKeepsPositionPartFirst(testCase)
            % constrainXY with MPC_XY_VEL_MAX 12: position part v0 (from the error), feed-forward v1.
            p = ctrlPositionTest.frozen();
            cases = {[20; 0], [5; 5], [12; 0]; [8; 0], [8; 0], [12; 0]; [0; 0], [0; 20], [0; 12]; ...
                [6; 0], [0; 20], [6; 10.3923048454]; [3; 4], [1; 1], [4; 5]; [8; 0], [8; 5e-4], [12; 0]};   % last: nearly equal parts, v0 kept
            for k = 1:size(cases, 1)
                [~, sp] = ctrlPositionTest.mstep("SpPos", [cases{k, 1} / p.MPC_XY_P; 0], "SpVel", [cases{k, 2}; NaN]);
                testCase.verifyEqual([sp.vx; sp.vy], cases{k, 3}, "AbsTol", 1e-9, "case " + k);
            end
        end

        function tiltLimitedToTiltmaxAir(testCase)
            p = ctrlPositionTest.params();
            att = ctrlPositionTest.step("SpPos", [NaN; NaN; 0], "SpAcc", [30; 0; NaN]);
            testCase.verifyEqual(ctrlPositionTest.tilt(att.q_d), deg2rad(p.MPC_TILTMAX_AIR), "AbsTol", 1e-9);
            att = ctrlPositionTest.mstep("SpPos", [NaN; NaN; 0], "SpAcc", [30; 0; NaN]);
            ctrlPositionTest.verifyQuat(testCase, att.q_d, [0.9238795325; 0; -0.3826834324; 0]);
            testCase.verifyEqual(att.thrust_body(3), -0.7071067812, "AbsTol", 1e-9);
        end

        function thrustNeverBelowMin(testCase)
            p = ctrlPositionTest.params();
            [att, ~, ~, s] = ctrlPositionTest.step("SpPos", [0; 0; NaN], "SpAcc", [NaN; NaN; 20]);
            testCase.verifyEqual(att.thrust_body, [0; 0; -p.MPC_THR_MIN], "AbsTol", 1e-12);
            testCase.verifyEqual(s.vel_int(3), 0, "no z velocity controlled, nothing to integrate");
        end

        function yawSetpoint90DegRotatesBodyX(testCase)
            [att, sp] = ctrlPositionTest.step("SpPos", [0; 0; 0], "Yaw", pi / 2);
            ctrlPositionTest.verifyQuat(testCase, att.q_d, [0.7071067812; 0; 0; 0.7071067812]);
            testCase.verifyEqual(frames.rotateBodyToWorld(att.q_d, [1; 0; 0]), [0; 1; 0], "AbsTol", 1e-12);
            testCase.verifyEqual(sp.yaw, pi / 2);
        end

        function zIntegratorFrozenAtMaxThrust(testCase)
            s = ctrlPositionTest.stateWith([0; 0; 0.3]);
            [att, ~, ~, s] = ctrlPositionTest.step("State", s, "SpPos", [0; 0; -10]);
            testCase.verifyEqual(att.thrust_body(3), -1, "AbsTol", 1e-12);
            testCase.verifyEqual(s.vel_int(3), 0.3);
        end

        function zIntegratorFrozenAtMinThrust(testCase)
            p = ctrlPositionTest.params();
            s = ctrlPositionTest.stateWith([0; 0; 0.3]);
            [att, ~, ~, s] = ctrlPositionTest.step("State", s, "Vel", [0; 0; -2], "SpPos", [0; 0; 10]);
            testCase.verifyEqual(att.thrust_body(3), -p.MPC_THR_MIN, "AbsTol", 1e-12);
            testCase.verifyEqual(s.vel_int(3), 0.3);
        end

        function zIntegratorRunsBackOutOfSaturation(testCase)
            % The anti-windup only blocks integration further into the limit: at max thrust a positive z error and at min
            % thrust a negative z error are integrated (I dt e).
            p = ctrlPositionTest.params();
            s = ctrlPositionTest.stateWith([0; 0; -9]);   % acc z = -9 + P e > -g needed: thrust at maximum below
            [att, ~, ~, s1] = ctrlPositionTest.step("State", s, "SpPos", [NaN; NaN; NaN], ...
                "SpVel", [0; 0; 0.1], "SpAcc", [NaN; NaN; -20]);
            testCase.verifyEqual(att.thrust_body(3), -1, "AbsTol", 1e-12);
            testCase.verifyEqual(s1.vel_int(3) - s.vel_int(3), p.MPC_Z_VEL_I_ACC * 0.1 * 0.02, "AbsTol", 1e-12);
            s = ctrlPositionTest.stateWith([0; 0; 9]);
            [att, ~, ~, s1] = ctrlPositionTest.step("State", s, "SpVel", [0; 0; -0.1], "SpAcc", [NaN; NaN; 20]);
            testCase.verifyEqual(att.thrust_body(3), -p.MPC_THR_MIN, "AbsTol", 1e-12);
            testCase.verifyEqual(s1.vel_int(3) - s.vel_int(3), -p.MPC_Z_VEL_I_ACC * 0.1 * 0.02, "AbsTol", 1e-12);
        end

        function zIntegratorClampedToGravity(testCase)
            g = ctrlPositionTest.G;
            for sgn = [1 -1]
                s = ctrlPositionTest.stateWith([0; 0; sgn * 20]);
                [~, sp, ~, s] = ctrlPositionTest.step("State", s, "SpPos", [0; 0; 0]);
                testCase.verifyEqual(sp.acceleration(3), sgn * g, "AbsTol", 1e-12);
                testCase.verifyEqual(s.vel_int(3), sgn * g, "AbsTol", 1e-12);
            end
        end

        function xyMarginAndTrackingAntiWindup(testCase)
            [att, sp, ~, s] = ctrlPositionTest.mstep("SpPos", [30; -20; -10], "Yaw", 0.3);
            testCase.verifyEqual([sp.vx; sp.vy; sp.vz], [9.9846035321; -6.6564023547; -3], "AbsTol", 1e-9);
            testCase.verifyEqual(sp.thrust, [0.2496150883; -0.1664100589; -0.9539392014], "AbsTol", 1e-9);
            testCase.verifyEqual(s.vel_int, [-0.0363588228; 0.0242392152; 0], "AbsTol", 1e-9);
            testCase.verifyEqual(att.thrust_body(3), -1, "AbsTol", 1e-9);
            ctrlPositionTest.verifyQuat(testCase, att.q_d, [0.9789655143; -0.1007959303; -0.1134485775; 0.1363676006]);
        end

        function generalCaseMatchesMirror(testCase)
            p = ctrlPositionTest.frozen("MPC_THR_HOVER", 0.59);
            s = ctrl.positionControlInit(p, true);
            s.vel_int = [0.05; -0.02; 0.1];
            [att, sp, valid, s] = ctrlPositionTest.step("P", p, "State", s, "Pos", [0.2; -0.1; -2.3], "Vel", [0.3; -0.2; 0.1], ...
                "ZDeriv", 0.1, "Heading", 0.4, "SpPos", [1; -2; -2.5], "SpVel", [0.1; 0.2; NaN], "SpAcc", [0.3; -0.1; NaN], ...
                "Yaw", 0.7, "Yawspeed", 0.1);
            testCase.verifyTrue(valid);
            testCase.verifyEqual(s.vel_deriv, [5.7880431764; -3.8586954510; 1.9293477255], "AbsTol", 1e-9);
            testCase.verifyEqual([sp.vx; sp.vy; sp.vz], [0.86; -1.605; -0.2], "AbsTol", 1e-9);
            testCase.verifyEqual(sp.acceleration, [0.2003913647; -1.8772609098; -1.1], "AbsTol", 1e-9);
            testCase.verifyEqual(sp.thrust, [0.0134085260; -0.1256107111; -0.6561795822], "AbsTol", 1e-9);
            testCase.verifyEqual(s.vel_int, [0.05448; -0.03124; 0.088], "AbsTol", 1e-9);
            ctrlPositionTest.verifyQuat(testCase, att.q_d, [0.9336753816; -0.0920483897; 0.0232969184; 0.3453036769]);
            testCase.verifyEqual(att.thrust_body, [0; 0; -0.6682286161], "AbsTol", 1e-9);
            testCase.verifyEqual(att.yaw_sp_move_rate, 0.1);
            testCase.verifyEqual(sp.yawspeed, 0.1);
            testCase.verifyEqual(s.acc_sp_prev, sp.acceleration);
            testCase.verifyEqual(s.vel_prev, [0.3; -0.2; 0.1]);
        end

        function accDecoupleZeroUsesTheVerticalAcceleration(testCase)
            % MPC_ACC_DECOUPLE 0: body_z = normalize(-ax, -ay, g - az); with az = -3 the tilt for ax = 2 is atan(2 / (g + 3)).
            g = ctrlPositionTest.G;
            att = ctrlPositionTest.mstep("P", ctrlPositionTest.frozen("MPC_ACC_DECOUPLE", 0), "SpAcc", [2; 0; -3]);
            testCase.verifyEqual(ctrlPositionTest.tilt(att.q_d), atan(2 / (g + 3)), "AbsTol", 1e-12);
            att = ctrlPositionTest.mstep("SpAcc", [2; 0; -3]);
            testCase.verifyEqual(ctrlPositionTest.tilt(att.q_d), atan(2 / g), "AbsTol", 1e-12, "decoupled (default)");
        end

        function unpairedXYSetpointIsInvalid(testCase)
            % Failsafe at rest: hold zero velocity; its limits are the parameter limits, not the ramped speed_up.
            p = ctrlPositionTest.params();
            for speedUp = [p.MPC_Z_VEL_MAX_UP, -2]
                [att, sp, valid] = ctrlPositionTest.step("SpAcc", [0.3; NaN; NaN], "SpeedUp", speedUp);
                testCase.verifyFalse(valid);
                testCase.verifyEqual([sp.vx; sp.vy; sp.vz], zeros(3, 1));
                testCase.verifyTrue(all(isnan([sp.x; sp.y; sp.z])));
                testCase.verifyEqual(att.thrust_body, [0; 0; -p.MPC_THR_HOVER], "AbsTol", 1e-12);
            end
        end

        function eachAxisNeedsItsSetpointAndEstimate(testCase)
            % No setpoint on z; a position setpoint without a position estimate; a velocity setpoint without velocity.
            [~, ~, valid] = ctrlPositionTest.step("SpPos", [0; 0; NaN]);
            testCase.verifyFalse(valid, "z has no setpoint");
            [~, ~, valid] = ctrlPositionTest.step("SpPos", [0; 0; 0], "Lpos", struct("xy_valid", false));
            testCase.verifyFalse(valid, "xy position setpoint, position invalid");
            [~, ~, valid] = ctrlPositionTest.step("SpPos", [0; 0; 0], "Lpos", struct("z_valid", false));
            testCase.verifyFalse(valid, "z position setpoint, position invalid");
            [~, ~, valid] = ctrlPositionTest.step("SpVel", [0; 0; 0], "Lpos", struct("v_z_valid", false));
            testCase.verifyFalse(valid, "z velocity setpoint, velocity invalid");
            [~, ~, valid] = ctrlPositionTest.step("SpPos", [0; 0; 0], "Pos", [NaN; 0; 0]);
            testCase.verifyFalse(valid, "non-finite position counts as invalid");
            [~, ~, valid] = ctrlPositionTest.step("SpAcc", [0; 0; 0]);
            testCase.verifyTrue(valid, "acceleration setpoints need no estimate");
        end

        function failsafeWithoutHorizontalVelocityDescends(testCase)
            p = ctrlPositionTest.params();
            [~, sp, valid] = ctrlPositionTest.step("SpPos", [0; 0; 0], "Lpos", struct("v_xy_valid", false));
            testCase.verifyFalse(valid);
            testCase.verifyEqual(sp.acceleration(1:2), [0; 0]);
            testCase.verifyEqual(sp.vz, p.MPC_LAND_SPEED, "AbsTol", 1e-12);
            testCase.verifyTrue(all(isnan([sp.vx; sp.vy])));
        end

        function failsafeWithoutVerticalVelocityDescendsBelowHover(testCase)
            p = ctrlPositionTest.params();
            [att, sp, valid] = ctrlPositionTest.step("SpPos", [0; 0; 0], "Lpos", struct("v_z_valid", false));
            testCase.verifyFalse(valid);
            testCase.verifyTrue(isnan(sp.vz));
            testCase.verifyEqual(sp.acceleration(3), 0.3, "AbsTol", 1e-12);
            testCase.verifyEqual(att.thrust_body(3), 0.3 * p.MPC_THR_HOVER / ctrlPositionTest.G - p.MPC_THR_HOVER, "AbsTol", 1e-12);
        end

        function invalidVelocityResetsTheDerivative(testCase)
            [~, ~, ~, s] = ctrlPositionTest.step("Vel", [1; 2; 3], "SpPos", [0; 0; 0]);
            testCase.verifyNotEqual(s.vel_deriv, zeros(3, 1));
            [~, ~, ~, s1] = ctrlPositionTest.step("State", s, "Vel", [1; 2; 3], "SpPos", [0; 0; 0], "Lpos", struct("v_xy_valid", false));
            testCase.verifyEqual(s1.vel_prev(1:2), [0; 0]);
            testCase.verifyEqual(s1.vel_deriv(1:2), [0; 0]);
            testCase.verifyNotEqual(s1.vel_deriv(3), 0, "z keeps its filter");
            [~, ~, ~, s2] = ctrlPositionTest.step("State", s, "Vel", [1; 2; 3], "SpPos", [0; 0; 0], "Lpos", struct("v_z_valid", false));
            testCase.verifyEqual([s2.vel_prev(3) s2.vel_deriv(3)], [0 0]);
            testCase.verifyNotEqual(s2.vel_deriv(1), 0, "xy keeps its filter");
        end

        function velocityOnlyZWithNanPosition(testCase)
            [att, sp] = ctrlPositionTest.mstep("SpPos", [0; 0; NaN], "SpVel", [NaN; NaN; 0.4], "Vel", [0; 0; 0.1]);
            testCase.verifyEqual(sp.vz, 0.4);
            testCase.verifyEqual(sp.acceleration(3), 1.2, "AbsTol", 1e-12);
            testCase.verifyEqual(att.thrust_body(3), -0.4388170272, "AbsTol", 1e-9);
        end

        function nanYawKeepsHeading(testCase)
            [att, sp] = ctrlPositionTest.step("SpPos", [0; 0; 0], "Yaw", NaN, "Heading", 0.4);
            testCase.verifyEqual(sp.yaw, 0.4);
            ctrlPositionTest.verifyQuat(testCase, att.q_d, [cos(0.2); 0; 0; sin(0.2)]);
        end

        function nanYawspeedIsZero(testCase)
            [att, sp] = ctrlPositionTest.step("SpPos", [0; 0; 0], "Yawspeed", NaN);
            testCase.verifyEqual(att.yaw_sp_move_rate, 0);
            testCase.verifyEqual(sp.yawspeed, 0);
        end

        function negativeUpLimitForcesDescent(testCase)
            p = ctrlPositionTest.params();
            s = ctrl.positionControlInit(p, false);
            s.tilt_limit = deg2rad(p.MPC_TILTMAX_LND);
            [att, sp] = ctrlPositionTest.step("State", s, "SpeedUp", -ctrlPositionTest.G / 4, "SpPos", [0; 0; -2.5 / p.MPC_Z_P]);
            testCase.verifyEqual(sp.vz, 2.4516625, "AbsTol", 1e-9);
            testCase.verifyEqual(att.thrust_body(3), -p.MPC_THR_MIN, "AbsTol", 1e-12);
        end

        function nonFiniteSpeedUpUsesTheParameterLimit(testCase)
            p = ctrlPositionTest.params();
            [~, sp] = ctrlPositionTest.step("SpeedUp", NaN, "SpPos", [0; 0; -10]);
            testCase.verifyEqual(sp.vz, -p.MPC_Z_VEL_MAX_UP, "AbsTol", 1e-12);
            [~, sp] = ctrlPositionTest.step("SpeedUp", 100, "SpPos", [0; 0; -10]);
            testCase.verifyEqual(sp.vz, -p.MPC_Z_VEL_MAX_UP, "AbsTol", 1e-12, "never above MPC_Z_VEL_MAX_UP");
            [~, sp] = ctrlPositionTest.step("SpeedUp", 0.5, "SpPos", [0; 0; -10]);
            testCase.verifyEqual(sp.vz, -0.5, "AbsTol", 1e-12);
        end

        function noThrustBeforeTakeoff(testCase)
            for state = 1:3
                s = ctrlPositionTest.stateWith([0.2; -0.1; 0.3]);
                [att, sp, valid, s] = ctrlPositionTest.step("State", s, "Takeoff", state, "SpPos", [5; 5; -5], "Yaw", 1);
                testCase.verifyTrue(valid);
                testCase.verifyEqual(att.thrust_body, [0; 0; -0.001], "AbsTol", 1e-15, "state " + state);
                testCase.verifyEqual(s.vel_int, zeros(3, 1));
                testCase.verifyEqual(sp.acceleration, [0; 0; 100]);
                testCase.verifyTrue(all(isnan([sp.x; sp.y; sp.z; sp.vx; sp.vy; sp.vz])));
                testCase.verifyEqual(sp.yaw, 0, "yaw setpoint dropped: heading");
            end
        end

        function groundContactInFlightResets(testCase)
            p = ctrlPositionTest.params();
            s = ctrlPositionTest.stateWith([0.2; -0.1; 0.3]);
            [att, ~, ~, s1] = ctrlPositionTest.step("State", s, "Ground", true, "SpPos", [0; 0; -5]);
            testCase.verifyEqual(att.thrust_body, [0; 0; -p.MPC_THR_MIN], "AbsTol", 1e-12);
            testCase.verifyEqual(s1.vel_int, zeros(3, 1));
            [att, ~, ~, s1] = ctrlPositionTest.step("State", s, "Ground", true, "Takeoff", 4, "SpPos", [0; 0; -5]);
            testCase.verifyLessThan(att.thrust_body(3), -p.MPC_THR_MIN, "during rampup ground contact does not reset");
            testCase.verifyNotEqual(s1.vel_int, zeros(3, 1));
        end

        function rampupDropsAccelerationFeedForward(testCase)
            [~, sp, ~, s] = ctrlPositionTest.step("Takeoff", 4, "SpeedUp", 0.5, "SpPos", [0; 0; NaN], ...
                "SpVel", [NaN; NaN; -1.5], "SpAcc", [NaN; NaN; -3]);
            p = ctrlPositionTest.params();
            testCase.verifyEqual(sp.vz, -0.5, "AbsTol", 1e-12);
            testCase.verifyEqual(sp.acceleration(3), -0.5 * p.MPC_Z_VEL_P_ACC, "AbsTol", 1e-12);
            testCase.verifyEqual(s.vel_int(3), -0.5 * p.MPC_Z_VEL_I_ACC * 0.02, "AbsTol", 1e-12);
            [~, sp] = ctrlPositionTest.step("SpPos", [0; 0; NaN], "SpVel", [NaN; NaN; -1.5], "SpAcc", [NaN; NaN; -3]);
            testCase.verifyEqual(sp.acceleration(3), -3 - 1.5 * p.MPC_Z_VEL_P_ACC, "AbsTol", 1e-12, "in flight the feed-forward stays");
        end

        function notFlyingUsesTheParameterHoverThrust(testCase)
            % PX4 order: the estimate is applied first, in any state (the integrator takes the difference), then the hover
            % thrust of a vehicle not yet flying is set back to MPC_THR_HOVER. States 1 to 3 also reset the integrator.
            p = ctrlPositionTest.params();
            for state = 1:4
                [~, ~, ~, s] = ctrlPositionTest.step("Takeoff", state, "Hover", 0.8, "SpPos", [0; 0; 0]);
                testCase.verifyEqual(s.hover, p.MPC_THR_HOVER, "state " + state);
                expected = (state == 4) * ctrlPositionTest.G * (1 - p.MPC_THR_HOVER / 0.8);
                testCase.verifyEqual(s.vel_int(3), expected, "AbsTol", 1e-12, "state " + state);
            end
            [~, ~, ~, s] = ctrlPositionTest.step("Hover", 0.8, "SpPos", [0; 0; 0]);
            testCase.verifyEqual(s.hover, 0.8);
        end

        function hoverChangeKeepsThrust(testCase)
            [~, ~, ~, s] = ctrlPositionTest.mstep("SpPos", [0; 0; 0], "Hover", 0.5);
            [att, ~, ~, s] = ctrlPositionTest.mstep("State", s, "SpPos", [0; 0; 0], "Hover", 0.55);
            testCase.verifyEqual(s.hover, 0.55);
            testCase.verifyEqual(s.vel_int(3), 0.8915136364, "AbsTol", 1e-9);
            testCase.verifyEqual(att.thrust_body(3), -0.5, "AbsTol", 1e-12);
        end

        function hoverChangeKeepsThrustWhileAccelerating(testCase)
            % With a non-zero previous acceleration setpoint the thrust a_z h / g - h is still unchanged.
            [a1, sp1, ~, s] = ctrlPositionTest.mstep("SpAcc", [0; 0; -2], "Hover", 0.5);
            s.vel_int = [0; 0; 0.25];
            [a2, sp2, ~, s2] = ctrlPositionTest.mstep("State", s, "SpAcc", [0; 0; -2], "Hover", 0.6);
            testCase.verifyEqual(sp1.acceleration(3), -2);
            testCase.verifyEqual(sp2.acceleration(3), -2, "no velocity control: the integrator does not reach the output");
            g = ctrlPositionTest.G;
            testCase.verifyEqual(s2.vel_int(3), 0.25 + (-2 - g) * 0.5 / 0.6 + g + 2, "AbsTol", 1e-12);
            testCase.verifyEqual(a1.thrust_body(3), -2 * 0.5 / g - 0.5, "AbsTol", 1e-12);
            testCase.verifyEqual(a2.thrust_body(3), -2 * 0.6 / g - 0.6, "AbsTol", 1e-12);
        end

        function hoverEstimateIsClampedAndOptional(testCase)
            [~, ~, ~, s] = ctrlPositionTest.step("Hover", 0.95, "SpPos", [0; 0; 0]);
            testCase.verifyEqual(s.hover, 0.9);
            [~, ~, ~, s] = ctrlPositionTest.step("Hover", 0.05, "SpPos", [0; 0; 0]);
            testCase.verifyEqual(s.hover, 0.1);
            p = ctrlPositionTest.params();
            for none = [NaN Inf -Inf]
                [~, ~, ~, s] = ctrlPositionTest.step("Hover", none, "SpPos", [0; 0; 0]);
                testCase.verifyEqual(s.hover, p.MPC_THR_HOVER);
                testCase.verifyEqual(s.vel_int(3), 0);
            end
        end

        function hoverChangeWithoutAPreviousAccelerationKeepsTheIntegrator(testCase)
            s = ctrlPositionTest.stateWith([0; 0; 0.25]);
            s.acc_sp_prev = [0; 0; NaN];
            [~, ~, ~, s] = ctrlPositionTest.step("State", s, "Hover", 0.8, "SpPos", [0; 0; 0]);
            testCase.verifyEqual(s.hover, 0.8);
            testCase.verifyEqual(s.vel_int(3), 0.25);
        end

        function blendKeepsAnInvalidVerticalVelocityInvalid(testCase)
            p = ctrlPositionTest.params();
            [att, sp, valid] = ctrlPositionTest.step("SpPos", [0; 0; NaN], "SpVel", [NaN; NaN; 0.7], "ZDeriv", 0.3, ...
                "Lpos", struct("v_z_valid", false));
            testCase.verifyFalse(valid);
            testCase.verifyTrue(isnan(sp.vz), "failsafe descent, not a velocity setpoint");
            testCase.verifyEqual(att.thrust_body(3), 0.3 * p.MPC_THR_HOVER / ctrlPositionTest.G - p.MPC_THR_HOVER, "AbsTol", 1e-12);
        end

        function noThrustSetpointTiltsByTheLimitWithAccDecoupleZero(testCase)
            % PX4 does not force decoupling before takeoff or on ground contact: the 100 m/s^2 downward acceleration puts body_z
            % at (0, 0, -1), and limitTilt's parallel corner case (rejection x = 1) tilts it by the slewed tilt limit toward
            % +X NED (+pitch at zero heading). The thrust stays at its minimum.
            p = ctrlPositionTest.frozen("MPC_ACC_DECOUPLE", 0);
            [att, ~, ~, s] = ctrlPositionTest.mstep("P", p, "Takeoff", 3, "SpPos", [1; 0; 0]);
            testCase.verifyEqual(ctrlPositionTest.tilt(att.q_d), s.tilt_limit, "AbsTol", 1e-12);
            ctrlPositionTest.verifyQuat(testCase, att.q_d, [cos(s.tilt_limit / 2); 0; sin(s.tilt_limit / 2); 0]);
            testCase.verifyEqual(att.thrust_body, [0; 0; -0.001], "AbsTol", 1e-15);
            [att, ~, ~, s] = ctrlPositionTest.mstep("P", p, "State", s, "Ground", true, "SpPos", [1; 0; 0]);
            testCase.verifyEqual(ctrlPositionTest.tilt(att.q_d), s.tilt_limit, "AbsTol", 1e-12);
            ctrlPositionTest.verifyQuat(testCase, att.q_d, [cos(s.tilt_limit / 2); 0; sin(s.tilt_limit / 2); 0]);
            testCase.verifyEqual(att.thrust_body, [0; 0; -p.MPC_THR_MIN], "AbsTol", 1e-15);
        end

        function zDerivBlendNeedsAFiniteDerivativeAndValidZ(testCase)
            % PX4 blends only with a finite z_deriv and valid z and vz; otherwise vz is used as it is.
            base = {"SpPos", [0; 0; NaN], "SpVel", [NaN; NaN; 0.35], "Vel", [0; 0; 0.1]};
            [~, sp, valid] = ctrlPositionTest.mstep(base{:}, "ZDeriv", NaN);
            testCase.verifyTrue(valid);
            testCase.verifyEqual(sp.acceleration(3), 4 * (0.35 - 0.1), "AbsTol", 1e-12);
            [~, sp, valid] = ctrlPositionTest.mstep(base{:}, "ZDeriv", 0.3, "Lpos", struct("z_valid", false));
            testCase.verifyTrue(valid);
            testCase.verifyEqual(sp.acceleration(3), 4 * (0.35 - 0.1), "AbsTol", 1e-12);
        end

        function tiltLimitSlewsFromZero(testCase)
            p = ctrlPositionTest.params();
            s = ctrl.positionControlInit(p, false);
            testCase.verifyEqual(s.tilt_limit, 0);
            for k = 1:3
                [~, ~, ~, s] = ctrlPositionTest.step("State", s, "Takeoff", 3, "SpPos", [0; 0; 0]);
            end
            testCase.verifyEqual(s.tilt_limit, 0.012, "AbsTol", 1e-15);
            s = ctrl.positionControlInit(p, true);
            testCase.verifyEqual(s.tilt_limit, deg2rad(p.MPC_TILTMAX_AIR), "AbsTol", 1e-15);
        end

        function tiltLimitSlewsToTheLandLimitAndBack(testCase)
            p = ctrlPositionTest.params();
            air = deg2rad(p.MPC_TILTMAX_AIR);
            lnd = deg2rad(p.MPC_TILTMAX_LND);
            s = ctrl.positionControlInit(p, true);
            [att, ~, ~, s1] = ctrlPositionTest.step("State", s, "Takeoff", 4, "SpPos", [NaN; NaN; 0], "SpAcc", [30; 0; NaN]);
            testCase.verifyEqual(s1.tilt_limit, air - 0.004, "AbsTol", 1e-15, "down at 0.2 rad/s");
            testCase.verifyEqual(ctrlPositionTest.tilt(att.q_d), air - 0.004, "AbsTol", 1e-9, "the slewed limit is applied");
            s = s1;
            for k = 1:200
                [~, ~, ~, s] = ctrlPositionTest.step("State", s, "Takeoff", 4, "SpPos", [0; 0; 0]);
            end
            testCase.verifyEqual(s.tilt_limit, lnd, "AbsTol", 1e-15, "stops at MPC_TILTMAX_LND");
            [~, ~, ~, s] = ctrlPositionTest.step("State", s, "SpPos", [0; 0; 0]);
            testCase.verifyEqual(s.tilt_limit, lnd + 0.004, "AbsTol", 1e-15, "up again in flight");
        end

        function velocityDerivativeFilter(testCase)
            p = ctrlPositionTest.frozen();
            s = ctrl.positionControlInit(p, true);
            expected = [0 1.9293477255 3.1142189218 3.8418844086 4.2887659450];
            for k = 0:4
                [~, ~, ~, s] = ctrlPositionTest.mstep("State", s, "Vel", [0.1 * k; 0; 0], "SpPos", [0; 0; 0]);
                testCase.verifyEqual(s.vel_deriv(1), expected(k + 1), "AbsTol", 1e-9, "k = " + k);
            end
        end

        function zDerivBlendBelowLandSpeed(testCase)
            base = {"SpPos", [0; 0; NaN], "Vel", [0; 0; 0.1], "ZDeriv", 0.3};
            [~, sp] = ctrlPositionTest.mstep(base{:}, "SpVel", [NaN; NaN; 0.35]);   % weight 0.35 / 0.7: velocity used 0.2
            testCase.verifyEqual(sp.acceleration(3), 0.6, "AbsTol", 1e-12);
            [~, sp] = ctrlPositionTest.mstep(base{:}, "SpVel", [NaN; NaN; 1.4]);    % weight 1: z_deriv
            testCase.verifyEqual(sp.acceleration(3), 4 * (1.4 - 0.3), "AbsTol", 1e-12);
            [~, sp] = ctrlPositionTest.mstep(base{:}, "SpVel", [NaN; NaN; -0.35]);  % weight from the magnitude
            testCase.verifyEqual(sp.acceleration(3), 4 * (-0.35 - 0.2), "AbsTol", 1e-12);
            [~, sp] = ctrlPositionTest.mstep("SpPos", [0; 0; 0], "Vel", [0; 0; 0.1], "ZDeriv", 0.3, "SpVel", [NaN; NaN; 0.35]);
            testCase.verifyEqual(sp.acceleration(3), 4 * (0.35 - 0.1), "AbsTol", 1e-12, "position controlled: vz only");
        end

        function xyIntegralResetWhenXYUncontrolled(testCase)
            s = ctrlPositionTest.stateWith([0.2; -0.1; 0.3]);
            [~, ~, valid, s1] = ctrlPositionTest.step("State", s, "SpPos", [NaN; NaN; 0], "SpAcc", [0; 0; NaN]);
            testCase.verifyTrue(valid);
            testCase.verifyEqual(s1.vel_int, [0; 0; 0.3]);
            % z integrator 0 here: the produced xy acceleration then equals the setpoint and the tracking anti-windup is silent.
            s = ctrlPositionTest.stateWith([0.2; -0.1; 0]);
            [~, ~, ~, s1] = ctrlPositionTest.step("State", s, "SpPos", [0; 0; 0]);
            testCase.verifyEqual(s1.vel_int(1:2), [0.2; -0.1], "AbsTol", 1e-12, "position setpoint: kept");
            [~, ~, ~, s1] = ctrlPositionTest.step("State", s, "SpPos", [NaN; NaN; 0], "SpVel", [0; 0; NaN]);
            testCase.verifyEqual(s1.vel_int(1:2), [0.2; -0.1], "AbsTol", 1e-12, "velocity setpoint: kept");
        end

        function parameterLimitsAreDerivedAsPx4(testCase)
            p = ctrlPositionTest.frozen("MPC_TILTMAX_AIR", 95, "MPC_TILTMAX_LND", 93);
            s = ctrl.positionControlInit(p, true);
            testCase.verifyEqual(s.tilt_limit, deg2rad(89), "AbsTol", 1e-15, "MPC_TILTMAX_AIR at most 89");
            for k = 1:5
                [~, ~, ~, s] = ctrlPositionTest.mstep("P", p, "State", s, "Takeoff", 4, "SpPos", [0; 0; 0]);
            end
            testCase.verifyEqual(s.tilt_limit, deg2rad(89), "AbsTol", 1e-15, "MPC_TILTMAX_LND at most MPC_TILTMAX_AIR");
            [~, sp] = ctrlPositionTest.mstep("P", ctrlPositionTest.frozen("MPC_LAND_SPEED", 2), "SpPos", [0; 0; 0], ...
                "Lpos", struct("v_xy_valid", false));
            testCase.verifyEqual(sp.vz, 1.5, "MPC_LAND_SPEED at most MPC_Z_VEL_MAX_DN");
            s = ctrl.positionControlInit(ctrlPositionTest.frozen("MPC_THR_HOVER", 0.05), true);
            testCase.verifyEqual(s.hover, 0.12, "MPC_THR_HOVER at least MPC_THR_MIN");
            s = ctrl.positionControlInit(ctrlPositionTest.frozen("MPC_THR_HOVER", 0.8, "MPC_THR_MAX", 0.7), true);
            testCase.verifyEqual(s.hover, 0.7, "MPC_THR_HOVER at most MPC_THR_MAX");
        end

        function thrustToAttitudeCorners(testCase)
            cases = {[0; 0; 0.5], 0.3, [0; 0.9887710779; 0.1494381325; 0], -0.5; ...
                [0.5; 0; 0], 0.3, [0.7071067812; 0; -0.7071067812; 0], -0.5; ...
                [0; 0; 0], 0.3, [0.9887710779; 0; 0; 0.1494381325], 0; ...
                [0.2; -0.1; -0.6], -2.5, [0.2978782375; 0.1272311712; -0.1236565543; -0.9379711303], -0.6403124237};
            for k = 1:size(cases, 1)
                [q, thrust] = ctrl.thrustToAttitude(cases{k, 1}, cases{k, 2});
                ctrlPositionTest.verifyQuat(testCase, q, cases{k, 3});
                testCase.verifyEqual(thrust, [0; 0; cases{k, 4}], "AbsTol", 1e-9, "case " + k);
            end
        end

        function dtIsClamped(testCase)
            args = {"Vel", [0.1; 0.2; 0.3], "SpPos", [1; 1; -1]};
            [a, ~, ~, sa] = ctrlPositionTest.step(args{:}, "Dt", 1e-6);
            [b, ~, ~, sb] = ctrlPositionTest.step(args{:}, "Dt", 0.002);
            testCase.verifyEqual({a, sa}, {b, sb});
            [a, ~, ~, sa] = ctrlPositionTest.step(args{:}, "Dt", 1);
            [b, ~, ~, sb] = ctrlPositionTest.step(args{:}, "Dt", 0.04);
            testCase.verifyEqual({a, sa}, {b, sb});
        end

        function sameInputsBitIdentical(testCase)
            args = {"Pos", [0.1; 0.2; -1], "Vel", [0.1; 0.2; 0.3], "SpPos", [1; 1; -1], "Yaw", 0.2};
            [a1, sp1, v1, s1] = ctrlPositionTest.step(args{:});
            [a2, sp2, v2, s2] = ctrlPositionTest.step(args{:});
            testCase.verifyEqual({a1, sp1, v1, s1}, {a2, sp2, v2, s2});
        end

        function initState(testCase)
            p = ctrlPositionTest.params();
            s = ctrl.positionControlInit(p, false);
            testCase.verifyEqual(s, struct("vel_int", zeros(3, 1), "hover", p.MPC_THR_HOVER, "acc_sp_prev", zeros(3, 1), ...
                "vel_prev", zeros(3, 1), "vel_deriv", zeros(3, 1), "tilt_limit", 0));
        end

        function badInputIsRejected(testCase)
            p = ctrlPositionTest.params();
            s = ctrl.positionControlInit(p, true);
            lpos = ctrlPositionTest.localPosition();
            sp = ctrlPositionTest.setpoint();
            f = @(varargin) ctrl.positionControl(varargin{:});
            good = {lpos, sp, uint8(5), 3, false, 0.59, s, p, 0.02};
            f(good{:});
            bad = {1, rmfield(lpos, "heading"); 1, setfield(lpos, "heading", NaN); 1, setfield(lpos, "x", [0; 0]); ...
                1, setfield(lpos, "xy_valid", 1); 2, rmfield(sp, "yaw"); 2, setfield(sp, "position", [0; 0]); ...
                2, setfield(sp, "yaw", [0; 0]); 3, 5; 3, uint8(0); 3, uint8(6); 4, [1 2]; 5, 0; 6, single(0.5); ...
                7, rmfield(s, "tilt_limit"); 7, setfield(s, "vel_int", [0; 0]); 7, setfield(s, "vel_int", [NaN; 0; 0]); ...
                7, setfield(s, "hover", 0); 9, 0; 9, NaN};
            for k = 1:size(bad, 1)
                args = good;
                args{bad{k, 1}} = bad{k, 2};
                testCase.verifyError(@() f(args{:}), "ctrl:input", "case " + k);
            end
            for q = {rmfield(p, "MPC_XY_P"), setfield(p, "MPC_Z_P", NaN), setfield(p, "MPC_XY_VEL_P_ACC", 0), ...
                    setfield(p, "MPC_LAND_SPEED", 0), setfield(p, "MPC_VELD_LP", 0), setfield(p, "MPC_VEL_LP", 1), ...
                    setfield(p, "MPC_ACC_DECOUPLE", 2), setfield(p, "MPC_THR_MIN", 2), ...
                    setfield(setfield(p, "MPC_THR_MAX", 0.2), "MPC_THR_HOVER", 0.2), setfield(p, "MPC_XY_VEL_MAX", 0)}
                testCase.verifyError(@() ctrl.positionControl(lpos, sp, uint8(5), 3, false, 0.59, s, q{1}, 0.02), "ctrl:params");
                testCase.verifyError(@() ctrl.positionControlInit(q{1}, true), "ctrl:params");
            end
            testCase.verifyError(@() ctrl.positionControlInit(p, 1), "ctrl:input");
            testCase.verifyError(@() ctrl.thrustToAttitude([0; 0], 0), "ctrl:input");
            testCase.verifyError(@() ctrl.thrustToAttitude([NaN; 0; 0], 0), "ctrl:input");
            testCase.verifyError(@() ctrl.thrustToAttitude([0; 0; -1], NaN), "ctrl:input");
        end
    end

    methods (Static, Access = private)
        function p = frozen(varargin)
            % Literal PX4 v1.18.0 defaults, independent of config/.
            p = struct("MPC_XY_P", 0.95, "MPC_Z_P", 1, "MPC_XY_VEL_P_ACC", 1.8, "MPC_XY_VEL_I_ACC", 0.4, "MPC_XY_VEL_D_ACC", 0.2, ...
                "MPC_Z_VEL_P_ACC", 4, "MPC_Z_VEL_I_ACC", 2, "MPC_Z_VEL_D_ACC", 0, "MPC_XY_VEL_MAX", 12, "MPC_Z_VEL_MAX_UP", 3, ...
                "MPC_Z_VEL_MAX_DN", 1.5, "MPC_TILTMAX_AIR", 45, "MPC_TILTMAX_LND", 12, "MPC_THR_MIN", 0.12, "MPC_THR_MAX", 1, ...
                "MPC_THR_HOVER", 0.5, "MPC_THR_XY_MARG", 0.3, "MPC_VELD_LP", 5, "MPC_VEL_LP", 0, "MPC_ACC_DECOUPLE", 1, ...
                "MPC_LAND_SPEED", 0.7, "MPC_TKO_SPEED", 1.5);
            for k = 1:2:numel(varargin)
                p.(varargin{k}) = varargin{k + 1};
            end
        end

        function p = params()
            p = px4test.effectiveParams("x500_corrected");
        end

        function lpos = localPosition()
            t = uint64(1000000);
            lpos = struct("timestamp", t, "timestamp_sample", t, "xy_valid", true, "z_valid", true, "v_xy_valid", true, ...
                "v_z_valid", true, "x", 0, "y", 0, "z", 0, "vx", 0, "vy", 0, "vz", 0, "z_deriv", 0, "ax", 0, "ay", 0, "az", 0, ...
                "heading", 0, "dist_bottom_valid", false, "dist_bottom", 0, "dist_bottom_sensor_bitfield", uint8(0));
        end

        function sp = setpoint()
            sp = struct("timestamp", uint64(1000000), "position", NaN(3, 1), "velocity", NaN(3, 1), "acceleration", NaN(3, 1), ...
                "yaw", 0, "yawspeed", NaN);
        end

        function s = stateWith(velInt)
            s = ctrl.positionControlInit(ctrlPositionTest.params(), true);
            s.vel_int = velInt;
        end

        function [att, sp, valid, s] = mstep(varargin)
            % step with the frozen PX4 defaults unless "P" is given.
            if ~any(strcmp(string(varargin(1:2:end)), "P"))
                varargin = [varargin, {"P", ctrlPositionTest.frozen()}];
            end
            [att, sp, valid, s] = ctrlPositionTest.step(varargin{:});
        end

        function [att, sp, valid, s] = step(varargin)
            o = struct("P", [], "State", [], "Takeoff", 5, "SpeedUp", [], "Ground", false, "Hover", [], "Dt", 0.02, ...
                "Pos", zeros(3, 1), "Vel", zeros(3, 1), "ZDeriv", [], "Heading", 0, "SpPos", NaN(3, 1), "SpVel", NaN(3, 1), ...
                "SpAcc", NaN(3, 1), "Yaw", 0, "Yawspeed", NaN, "Lpos", struct());
            for k = 1:2:numel(varargin)
                assert(isfield(o, varargin{k}), "unknown option %s", varargin{k});
                o.(varargin{k}) = varargin{k + 1};
            end
            if isempty(o.P), o.P = ctrlPositionTest.params(); end
            if isempty(o.State), o.State = ctrl.positionControlInit(o.P, true); end
            if isempty(o.SpeedUp), o.SpeedUp = o.P.MPC_Z_VEL_MAX_UP; end
            if isempty(o.Hover), o.Hover = o.P.MPC_THR_HOVER; end
            if isempty(o.ZDeriv), o.ZDeriv = o.Vel(3); end
            lpos = ctrlPositionTest.localPosition();
            lpos.x = o.Pos(1); lpos.y = o.Pos(2); lpos.z = o.Pos(3);
            lpos.vx = o.Vel(1); lpos.vy = o.Vel(2); lpos.vz = o.Vel(3);
            lpos.z_deriv = o.ZDeriv;
            lpos.heading = o.Heading;
            for name = reshape(string(fieldnames(o.Lpos)), 1, [])
                lpos.(name) = o.Lpos.(name);
            end
            trajectory = ctrlPositionTest.setpoint();
            trajectory.position = o.SpPos;
            trajectory.velocity = o.SpVel;
            trajectory.acceleration = o.SpAcc;
            trajectory.yaw = o.Yaw;
            trajectory.yawspeed = o.Yawspeed;
            [att, sp, valid, s] = ctrl.positionControl(lpos, trajectory, uint8(o.Takeoff), o.SpeedUp, o.Ground, o.Hover, ...
                o.State, o.P, o.Dt);
        end

        function verifyQuat(testCase, q, expected)
            % q and -q are one attitude.
            if dot(q, expected) < 0
                expected = -expected;
            end
            testCase.verifyEqual(q, expected, "AbsTol", 1e-9);
        end

        function a = tilt(q)
            z = frames.rotateBodyToWorld(q, [0; 0; 1]);
            a = atan2(hypot(z(1), z(2)), z(3));
        end
    end
end
