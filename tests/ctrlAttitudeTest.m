classdef ctrlAttitudeTest < matlab.unittest.TestCase
    % Attitude controller (issue #53): ctrl.attitudeControl and attitudeControlInit against PX4 v1.18.0
    % AttitudeControl.cpp (reduced attitude with yaw weight, critically damped reference model, feed-forward).
    % Two parameter sets: frozen() is a literal copy of the PX4 v1.18.0 defaults (MC_ROLL_P 4, MC_PITCH_P 4, MC_YAW_P 2.8,
    % MC_YAW_WEIGHT 0.4, rate limits 220 / 220 / 200 deg/s, MC_REF_W_N 50, MC_REF_FF 0, MC_REF_FF_MAX 100 deg/s) for the tests
    % that compare with numbers of the issue or of an independent NumPy transcription of the PX4 C++ ("mirror", kept outside
    % the repo); params() is config/ctrl/px4_default_gains.m, and behaviour tests compute their expectations from it, so a
    % retuned config does not break them. q is [w x y z] FRD to NED, dt is the 4 ms attitude group.

    properties (Constant)
        Dt = 0.004;
        Identity = [1; 0; 0; 0];
    end

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            for folder = ["src", "tests", "config/ctrl"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
        end
    end

    methods (Test)
        function zeroErrorGivesZeroRate(testCase)
            [r, s] = ctrlAttitudeTest.step(ctrlAttitudeTest.Identity, ctrlAttitudeTest.Identity);
            testCase.verifyEqual(r, zeros(3, 1));
            r = ctrlAttitudeTest.step(ctrlAttitudeTest.Identity, ctrlAttitudeTest.Identity, "State", s);
            testCase.verifyEqual(r, zeros(3, 1), "second call, reference already there");
        end

        function rollErrorAfterSnap(testCase)
            % First call snaps the reference to the setpoint: error = roll 0.1, rate x = MC_ROLL_P * 2 sin(0.05).
            p = ctrlAttitudeTest.params();
            r = ctrlAttitudeTest.step(ctrlAttitudeTest.Identity, ctrlAttitudeTest.rpy(0.1, 0, 0));
            testCase.verifyEqual(r, [p.MC_ROLL_P * 2 * sin(0.05); 0; 0], "AbsTol", 1e-12);
            r = ctrlAttitudeTest.mstep(ctrlAttitudeTest.Identity, ctrlAttitudeTest.rpy(0.1, 0, 0));
            testCase.verifyEqual(r, [0.3998333542; 0; 0], "AbsTol", 1e-9, "mirror, PX4 defaults");
            testCase.verifyEqual(r(1), 0.3998, "AbsTol", 1e-4, "issue value");
        end

        function yawErrorUsesYawP(testCase)
            % Yaw 0.1 rad: the yaw angle is scaled by MC_YAW_WEIGHT and the gain divided by it: (P / w) 2 sin(w 0.05).
            p = ctrlAttitudeTest.params();
            r = ctrlAttitudeTest.step(ctrlAttitudeTest.Identity, ctrlAttitudeTest.rpy(0, 0, 0.1));
            testCase.verifyEqual(r(3), p.MC_YAW_P / p.MC_YAW_WEIGHT * 2 * sin(p.MC_YAW_WEIGHT * 0.05), "AbsTol", 1e-12);
            testCase.verifyEqual(r(1:2), zeros(2, 1), "AbsTol", 1e-15);
            r = ctrlAttitudeTest.mstep(ctrlAttitudeTest.Identity, ctrlAttitudeTest.rpy(0, 0, 0.1));
            testCase.verifyEqual(r(3), 0.28, "AbsTol", 0.002, "issue value, PX4 defaults");
        end

        function smallYawGainEqualsYawP(testCase)
            % 0.01 rad of yaw error gives MC_YAW_P * 0.01 rad/s: the weight scales the angle, the gain is divided by it.
            % Without the divide the rate would be MC_YAW_WEIGHT times smaller.
            p = ctrlAttitudeTest.params();
            r = ctrlAttitudeTest.step(ctrlAttitudeTest.Identity, ctrlAttitudeTest.rpy(0, 0, 0.01));
            testCase.verifyEqual(r(3), p.MC_YAW_P * 0.01, "RelTol", 1e-4);
        end

        function rateIsClampedAtTheConfiguredLimits(testCase)
            % The limits are MC_ROLLRATE_MAX, MC_PITCHRATE_MAX, MC_YAWRATE_MAX (deg/s) taken from p, not constants of the code: the
            % expected values are computed from p, and a second parameter set shows the limit follows it.
            p = ctrlAttitudeTest.params();
            limit = deg2rad([p.MC_ROLLRATE_MAX; p.MC_PITCHRATE_MAX; p.MC_YAWRATE_MAX]);
            I = ctrlAttitudeTest.Identity;
            r = ctrlAttitudeTest.step(I, ctrlAttitudeTest.rpy(2, 0, 0));
            testCase.verifyEqual(r(1), limit(1), "AbsTol", 1e-12);
            r = ctrlAttitudeTest.mstep(I, ctrlAttitudeTest.rpy(2, 0, 0));
            testCase.verifyEqual(r(1), 3.8397, "AbsTol", 1e-4, "issue value for the PX4 default 220 deg/s");
            r = ctrlAttitudeTest.step(I, ctrlAttitudeTest.rpy(-2, 0, 0));
            testCase.verifyEqual(r(1), -limit(1), "AbsTol", 1e-12);
            r = ctrlAttitudeTest.step(I, ctrlAttitudeTest.rpy(0, 2, 0));
            testCase.verifyEqual(r(2), limit(2), "AbsTol", 1e-12, "pitch limit");
            r = ctrlAttitudeTest.step(I, ctrlAttitudeTest.rpy(0, 0, 3.0));
            testCase.verifyEqual(r(3), limit(3), "AbsTol", 1e-12, "yaw limit");
            q = ctrlAttitudeTest.params("MC_ROLLRATE_MAX", 100, "MC_PITCHRATE_MAX", 90, "MC_YAWRATE_MAX", 50);
            r = ctrlAttitudeTest.step(I, ctrlAttitudeTest.rpy(2, 0, 0), "P", q);
            testCase.verifyEqual(r(1), deg2rad(100), "AbsTol", 1e-12, "changed roll limit");
            r = ctrlAttitudeTest.step(I, ctrlAttitudeTest.rpy(0, 2, 0), "P", q);
            testCase.verifyEqual(r(2), deg2rad(90), "AbsTol", 1e-12, "changed pitch limit");
            r = ctrlAttitudeTest.step(I, ctrlAttitudeTest.rpy(0, 0, 3.0), "P", q);
            testCase.verifyEqual(r(3), deg2rad(50), "AbsTol", 1e-12, "changed yaw limit");
        end

        function referenceModelCriticallyDamped(testCase)
            % Roll 0.1 rad step after the snap, 10 steps of 4 ms. The model works on the error 2 sin(theta / 2), so the reference
            % roll is a hair below the linear response 0.1 (1 - (1 + w t) e^(-w t)) with w = MC_REF_W_N.
            p = ctrlAttitudeTest.params();
            [~, s] = ctrlAttitudeTest.step(ctrlAttitudeTest.Identity, ctrlAttitudeTest.Identity);
            for k = 1:10
                [~, s] = ctrlAttitudeTest.step(ctrlAttitudeTest.Identity, ctrlAttitudeTest.rpy(0.1, 0, 0), "State", s);
            end
            wt = p.MC_REF_W_N * 10 * ctrlAttitudeTest.Dt;
            testCase.verifyEqual(2 * asin(s.q_ref(2)), 0.1 * (1 - (1 + wt) * exp(-wt)), "AbsTol", 1e-4, "linear second-order response");
            testCase.verifyEqual(norm(s.q_ref), 1, "AbsTol", 1e-15);
            [~, s] = ctrlAttitudeTest.mstep(ctrlAttitudeTest.Identity, ctrlAttitudeTest.Identity);
            for k = 1:10
                [~, s] = ctrlAttitudeTest.mstep(ctrlAttitudeTest.Identity, ctrlAttitudeTest.rpy(0.1, 0, 0), "State", s);
            end
            roll = 2 * asin(s.q_ref(2));
            testCase.verifyEqual(roll, 0.05938576785724334, "AbsTol", 1e-9, "mirror, w t = 2");
            testCase.verifyEqual(roll, 0.0594, "AbsTol", 1e-4, "issue value");
        end

        function referenceModelApproachesTheSetpoint(testCase)
            % After w t = 20 the roll step is within 0.1 (1 + 20) e^-20 and the model rate has died out.
            p = ctrlAttitudeTest.params();
            n = ceil(20 / (p.MC_REF_W_N * ctrlAttitudeTest.Dt));
            [~, s] = ctrlAttitudeTest.step(ctrlAttitudeTest.Identity, ctrlAttitudeTest.Identity);
            for k = 1:n
                [~, s] = ctrlAttitudeTest.step(ctrlAttitudeTest.Identity, ctrlAttitudeTest.rpy(0.1, 0, 0), "State", s);
            end
            testCase.verifyEqual(2 * asin(s.q_ref(2)), 0.1, "AbsTol", 1e-8);
            testCase.verifyEqual(s.omega_correction, zeros(3, 1), "AbsTol", 1e-6);
        end

        function tiltIndependentOfYaw(testCase)
            % The roll/pitch rate magnitude for roll 0.5 + yaw 1.0 equals the roll-only case, MC_ROLL_P * 2 sin(0.25) (the yaw error does
            % not leak into the tilt rates). This alone does not isolate the reduced attitude (at q = I with equal roll and pitch
            % gains it holds for any weight); that is combinedTiltAndYawMatchesTheMirror and yawWeightScalesTheYawAngle.
            p = ctrlAttitudeTest.params();
            rBoth = ctrlAttitudeTest.step(ctrlAttitudeTest.Identity, ctrlAttitudeTest.rpy(0.5, 0, 1.0));
            rRoll = ctrlAttitudeTest.step(ctrlAttitudeTest.Identity, ctrlAttitudeTest.rpy(0.5, 0, 0));
            % With the yaw error the tilt error also has a pitch part, so the magnitude is taken on the gain-normalised rates
            % (roll and pitch gains may differ).
            tilt = @(r) hypot(r(1) / p.MC_ROLL_P, r(2) / p.MC_PITCH_P);
            testCase.verifyEqual(tilt(rBoth), tilt(rRoll), "AbsTol", 1e-9);
            testCase.verifyEqual(tilt(rBoth), 2 * sin(0.25), "AbsTol", 1e-9);
            testCase.verifyEqual(rRoll, [p.MC_ROLL_P * 2 * sin(0.25); 0; 0], "AbsTol", 1e-12);
        end

        function combinedTiltAndYawMatchesTheMirror(testCase)
            % Roll 0.5 + yaw 1.0 (yaw first): mirror (1.3789439867, 1.4198138967, 2.6949045539).
            r = ctrlAttitudeTest.mstep(ctrlAttitudeTest.Identity, ctrlAttitudeTest.rpy(0.5, 0, 1.0));
            testCase.verifyEqual(r, [1.3789439867; 1.4198138967; 2.6949045539], "AbsTol", 1e-8);
        end

        function yawWeightScalesTheYawAngle(testCase)
            % Roll 0.2, pitch 0.1, yaw 1.0 from the snap; mirror values for weight 0, 1 and 0.4.
            qsp = ctrlAttitudeTest.rpy(0.2, 0.1, 1.0);
            r0 = ctrlAttitudeTest.mstep(ctrlAttitudeTest.Identity, qsp, "P", ctrlAttitudeTest.frozen("MC_YAW_WEIGHT", 0));
            r1 = ctrlAttitudeTest.mstep(ctrlAttitudeTest.Identity, qsp, "P", ctrlAttitudeTest.frozen("MC_YAW_WEIGHT", 1));
            r4 = ctrlAttitudeTest.mstep(ctrlAttitudeTest.Identity, qsp);
            testCase.verifyEqual(r0, [0.100663289; 0.8856728695; 0], "AbsTol", 1e-8, "weight 0: no yaw action at all");
            testCase.verifyEqual(r1, [0.5092879182; 0.7315567961; 2.6435106085], "AbsTol", 1e-8);
            testCase.verifyEqual(r4, [0.272909088; 0.8485694781; 2.7366611713], "AbsTol", 1e-8);
        end

        function yawWeightIsClampedToZeroOne(testCase)
            % PX4 constrains MC_YAW_WEIGHT to [0, 1]: 2 acts as 1 (and the gain is divided by 1, not 2), -1 acts as 0.
            qsp = ctrlAttitudeTest.rpy(0.2, 0.1, 1.0);
            r1 = ctrlAttitudeTest.step(ctrlAttitudeTest.Identity, qsp, "P", ctrlAttitudeTest.params("MC_YAW_WEIGHT", 1));
            r2 = ctrlAttitudeTest.step(ctrlAttitudeTest.Identity, qsp, "P", ctrlAttitudeTest.params("MC_YAW_WEIGHT", 2));
            testCase.verifyEqual(r2, r1);
            r0 = ctrlAttitudeTest.step(ctrlAttitudeTest.Identity, qsp, "P", ctrlAttitudeTest.params("MC_YAW_WEIGHT", 0));
            rn = ctrlAttitudeTest.step(ctrlAttitudeTest.Identity, qsp, "P", ctrlAttitudeTest.params("MC_YAW_WEIGHT", -1));
            testCase.verifyEqual(rn, r0);
        end

        function tinyYawWeightDoesNotDivideTheGain(testCase)
            % Weight 5e-5 <= 1e-4: PX4 leaves the yaw gain at MC_YAW_P (no huge divide) and the weight kills the yaw action.
            p = ctrlAttitudeTest.params();
            r = ctrlAttitudeTest.step(ctrlAttitudeTest.Identity, ctrlAttitudeTest.rpy(0, 0, 0.5), "P", ctrlAttitudeTest.params("MC_YAW_WEIGHT", 5e-5));
            testCase.verifyEqual(r(3), p.MC_YAW_P * 2 * sin(5e-5 * 0.25), "AbsTol", 1e-12);
        end

        function referenceFrequencyHasALowerFloor(testCase)
            % PX4 setRefModelFrequency: MC_REF_W_N below 0.1 acts as 0.1.
            [~, s0] = ctrlAttitudeTest.step(ctrlAttitudeTest.Identity, ctrlAttitudeTest.Identity);
            qsp = ctrlAttitudeTest.rpy(0.1, 0, 0);
            [~, a] = ctrlAttitudeTest.step(ctrlAttitudeTest.Identity, qsp, "State", s0, "P", ctrlAttitudeTest.params("MC_REF_W_N", 0));
            [~, b] = ctrlAttitudeTest.step(ctrlAttitudeTest.Identity, qsp, "State", s0, "P", ctrlAttitudeTest.params("MC_REF_W_N", 0.1));
            [~, c] = ctrlAttitudeTest.step(ctrlAttitudeTest.Identity, qsp, "State", s0, "P", ctrlAttitudeTest.params("MC_REF_W_N", 0.2));
            testCase.verifyEqual(a, b);
            testCase.verifyGreaterThan(abs(c.q_ref(2) - b.q_ref(2)), 1e-8);
        end

        function generalAttitudesMatchTheMirror(testCase)
            % Arbitrary current attitude and setpoint (both tilted and yawed): snap, then a second call with yaw rate feed-forward 0.2.
            [q, qsp, expected] = ctrlAttitudeTest.generalCases();
            for k = 1:size(q, 2)
                [~, s] = ctrlAttitudeTest.mstep(q(:, k), qsp(:, k));
                r = ctrlAttitudeTest.mstep(q(:, k), qsp(:, k), "State", s, "YawSpeed", 0.2);
                testCase.verifyEqual(r, expected(:, k), "AbsTol", 1e-7, "case " + k);
            end
        end

        function opposingThrustDirectionUsesTheFullAttitude(testCase)
            % Vehicle upside down (roll pi) and level setpoint: e_z opposite, the corner case qd_red = qd. rpy(pi,0,0) has
            % w = 6e-17 < FLT_EPSILON, so PX4's canonical() skips w and the sign comes from x: qe = [6e-17; -1; 0; 0] becomes
            % [-6e-17; 1; 0; 0] and the command is +MC_ROLLRATE_MAX (earlier versions of this test expected the wrong sign,
            % following a canonical() that looked at w only; corrected with the advisor's agreement).
            p = ctrlAttitudeTest.params();
            r = ctrlAttitudeTest.step(ctrlAttitudeTest.rpy(pi, 0, 0), ctrlAttitudeTest.Identity);
            testCase.verifyEqual(r, [deg2rad(p.MC_ROLLRATE_MAX); 0; 0], "AbsTol", 1e-9, "full attitude error pi about x, clamped");
            % roll pi - 1e-6: w = 5e-7 > FLT_EPSILON decides (mirror)
            r = ctrlAttitudeTest.mstep(ctrlAttitudeTest.rpy(pi - 1e-6, 0, 0.3), ctrlAttitudeTest.Identity);
            testCase.verifyEqual(r, [-deg2rad(ctrlAttitudeTest.frozen().MC_ROLLRATE_MAX); -1.1955050598; -1.0460669276e-6], "AbsTol", 1e-9);
            % roll pi - 1e-7: w = 5e-8 < FLT_EPSILON, x decides: the sign flips (mirror)
            r = ctrlAttitudeTest.mstep(ctrlAttitudeTest.rpy(pi - 1e-7, 0, 0.3), ctrlAttitudeTest.Identity);
            testCase.verifyEqual(r, [deg2rad(ctrlAttitudeTest.frozen().MC_ROLLRATE_MAX); 1.1955050598; 1.0460669269e-7], "AbsTol", 1e-9);
        end

        function antipodalSetpointGivesTheSameRates(testCase)
            qsp = ctrlAttitudeTest.rpy(0.3, -0.2, 0.7);
            rPlus = ctrlAttitudeTest.step(ctrlAttitudeTest.rpy(0.1, 0.1, 0.1), qsp);
            rMinus = ctrlAttitudeTest.step(ctrlAttitudeTest.rpy(0.1, 0.1, 0.1), -qsp);
            testCase.verifyEqual(rMinus, rPlus, "AbsTol", 1e-12);
            rNeg = ctrlAttitudeTest.step(-ctrlAttitudeTest.rpy(0.1, 0.1, 0.1), qsp);
            testCase.verifyEqual(rNeg, rPlus, "AbsTol", 1e-12, "q and -q are one attitude");
        end

        function exactHalfTurnsAreIndependentOfTheQuaternionSign(testCase)
            % Scalar part exactly 0: the attitude error is a half turn and q, -q are one attitude. PX4's canonical() skips a scalar
            % part below FLT_EPSILON and takes the sign from the first vector component above it, so both signs give one command.
            I = ctrlAttitudeTest.Identity;
            for qsp = {[0; 0; 0; 1], [0; 1; 0; 0], [0; 0; 1; 0], [0; 0.6; 0; 0.8]}
                rPlus = ctrlAttitudeTest.step(I, qsp{1});
                rMinus = ctrlAttitudeTest.step(I, -qsp{1});
                testCase.verifyEqual(rMinus, rPlus, "setpoint sign " + mat2str(qsp{1}.'));
                rCur = ctrlAttitudeTest.step(-qsp{1}, I);   % current attitude a half turn away, sign flipped
                testCase.verifyEqual(ctrlAttitudeTest.step(qsp{1}, I), rCur, "current attitude sign " + mat2str(qsp{1}.'));
            end
            r = ctrlAttitudeTest.step(I, [0; 0; 0; 1]);
            testCase.verifyEqual(r(3), deg2rad(ctrlAttitudeTest.params().MC_YAWRATE_MAX), "AbsTol", 1e-12, ...
                "the half turn about z is a positive yaw command, clamped");
        end

        function antipodalSetpointDuringPropagationGivesTheSameReference(testCase)
            % The reference model works on canonical(q_ref^-1 q_sp): -q_sp must move the reference like +q_sp.
            I = ctrlAttitudeTest.Identity;
            qsp = ctrlAttitudeTest.rpy(0.3, -0.2, 0.5);
            [~, s0] = ctrlAttitudeTest.step(I, I);
            [rPlus, sPlus] = ctrlAttitudeTest.step(I, qsp, "State", s0);
            [rMinus, sMinus] = ctrlAttitudeTest.step(I, -qsp, "State", s0);
            testCase.verifyEqual(rMinus, rPlus, "AbsTol", 1e-12);
            testCase.verifyEqual(sMinus.q_ref, sPlus.q_ref, "AbsTol", 1e-12);
            testCase.verifyEqual(sMinus.omega_correction, sPlus.omega_correction, "AbsTol", 1e-12);
        end

        function referenceFollowsAnAttitudeSequence(testCase)
            % Roll 0.3 + yaw 0.2 setpoint held for 25 calls with yaw rate feed-forward 0.1, vehicle level; mirror rates and state.
            s = ctrl.attitudeControlInit(ctrlAttitudeTest.frozen());
            qsp = ctrlAttitudeTest.rpy(0.3, 0, 0.2);
            rates = zeros(3, 25);
            for k = 1:25
                [rates(:, k), s] = ctrl.attitudeControl(ctrlAttitudeTest.Identity, qsp, 0.1, s, ctrlAttitudeTest.frozen(), ctrlAttitudeTest.Dt);
            end
            testCase.verifyEqual(rates(:, 1), [1.180235212437; 0.190465722124; 0.553564158975], "AbsTol", 1e-8, "snap call");
            testCase.verifyEqual(rates(:, 2), [1.180174202979; 0.190843387633; 0.654670694989], "AbsTol", 1e-8);
            testCase.verifyEqual(rates(:, 5), [1.179996832671; 0.19193702839; 0.657875296493], "AbsTol", 1e-8);
            testCase.verifyEqual(rates(:, 10), [1.179719330871; 0.193635348917; 0.662852638499], "AbsTol", 1e-8);
            testCase.verifyEqual(rates(:, 25), [1.17900906304; 0.197914065316; 0.675397374088], "AbsTol", 1e-8);
            testCase.verifyEqual(s.q_ref, [0.98343412772054184; 0.14863153133901327; 0.015505590250516199; 0.10259415674072382], "AbsTol", 1e-9);
            testCase.verifyEqual(s.omega_command, [0; 0.029552020666133966; 0.095533648912560609], "AbsTol", 1e-9, "yaw axis in the reference body frame times 0.1");
        end

        function yawRateFeedForwardPassesAtUnityGain(testCase)
            % Level, level setpoint, yaw rate feed-forward 0.5 rad/s: the reference yaws away and the rate setpoint carries the full
            % 0.5 rad/s (MC_REF_FF = 0 does not scale it); mirror 0.5056.
            [~, s] = ctrlAttitudeTest.mstep(ctrlAttitudeTest.Identity, ctrlAttitudeTest.Identity);
            [r, ~] = ctrlAttitudeTest.mstep(ctrlAttitudeTest.Identity, ctrlAttitudeTest.Identity, "State", s, "YawSpeed", 0.5);
            testCase.verifyEqual(r, [0; 0; 0.5055999999], "AbsTol", 1e-8);
        end

        function feedForwardGainAddsTheModelAnticipation(testCase)
            % MC_REF_FF = 1: after one propagation step the model rate correction gamma e = 2500 0.004 e^-0.2 e adds
            % to the rate setpoint (mirror 0.8253959754 against 0.0069 without it).
            p = ctrlAttitudeTest.frozen("MC_REF_FF", 1);
            [~, s] = ctrlAttitudeTest.mstep(ctrlAttitudeTest.Identity, ctrlAttitudeTest.Identity, "P", p);
            [r, s1] = ctrlAttitudeTest.mstep(ctrlAttitudeTest.Identity, ctrlAttitudeTest.rpy(0.1, 0, 0), "State", s, "P", p);
            testCase.verifyEqual(r(1), 0.8253959754, "AbsTol", 1e-8);
            testCase.verifyEqual(s1.omega_correction(1), 0.8183896579, "AbsTol", 1e-8);
            rNoFf = ctrlAttitudeTest.mstep(ctrlAttitudeTest.Identity, ctrlAttitudeTest.rpy(0.1, 0, 0), "State", s);
            testCase.verifyEqual(r(1) - rNoFf(1), 0.8183896579, "AbsTol", 1e-8, "the whole model correction is added (roll axis: no rotation)");
            testCase.verifyLessThan(abs(rNoFf(1)), 0.01, "gain 0: only the small P part");
        end

        function feedForwardIsRotatedIntoTheBodyFrame(testCase)
            % Tilted, yawed vehicle with a small setpoint step: the model rate correction is expressed in the reference body
            % frame and enters rates_sp rotated by R(q^-1 q_ref). Mirror values for MC_REF_FF 0.7, 0, 1 and 2 (gain clamped to 1).
            q = ctrlAttitudeTest.rpy(0.22, -0.08, 0.42);
            q0 = ctrlAttitudeTest.rpy(0.2, -0.1, 0.4);
            q1 = ctrlAttitudeTest.rpy(0.25, -0.05, 0.45);
            expected = struct("ff0p7", [0.224160635314; 0.252638693518; 0.173400705617], "ff0", [-0.0838133292179; -0.0902849583787; -0.0410381981464], ...
                "ff1", [0.356149477257; 0.399605972902; 0.265303092944]);
            for c = {"ff0p7", 0.7; "ff0", 0; "ff1", 1; "ff1", 2}.'
                p = ctrlAttitudeTest.frozen("MC_REF_FF", c{2});
                [~, s] = ctrlAttitudeTest.mstep(q, q0, "P", p);
                [r, s1] = ctrlAttitudeTest.mstep(q, q1, "State", s, "P", p);
                testCase.verifyEqual(r, expected.(c{1}), "AbsTol", 1e-8, "MC_REF_FF " + c{2});
                testCase.verifyEqual(s1.omega_correction, [0.439727810979; 0.489946490217; 0.306589744178], "AbsTol", 1e-8);
            end
        end

        function nanYawRateFeedForwardCountsAsZero(testCase)
            % PX4 checks PX4_ISFINITE(yawspeed): a NaN yaw_sp_move_rate adds no command and does not poison the state.
            q = ctrlAttitudeTest.rpy(0.22, -0.08, 0.42);
            p = ctrlAttitudeTest.frozen("MC_REF_FF", 0.7);
            [~, s] = ctrlAttitudeTest.mstep(q, ctrlAttitudeTest.rpy(0.2, -0.1, 0.4), "P", p);
            q1 = ctrlAttitudeTest.rpy(0.25, -0.05, 0.45);
            [rNan, sNan] = ctrlAttitudeTest.mstep(q, q1, "State", s, "P", p, "YawSpeed", NaN);
            [rZero, sZero] = ctrlAttitudeTest.mstep(q, q1, "State", s, "P", p, "YawSpeed", 0);
            testCase.verifyEqual(rNan, [0.224160635314; 0.252638693518; 0.173400705617], "AbsTol", 1e-8);
            testCase.verifyEqual(rNan, rZero);
            testCase.verifyEqual(sNan, sZero);
            [rYaw, ~] = ctrlAttitudeTest.mstep(q, q1, "State", s, "P", p, "YawSpeed", 0.3);
            testCase.verifyEqual(rYaw, [0.223651647742; 0.252250219882; 0.169028674683], "AbsTol", 1e-8, "finite yaw rate: mirror");
        end

        function smallButValidSetpointIsAcceptedAndNormalised(testCase)
            % PX4 drops a setpoint only below norm 1e-3; 0.01 times a unit quaternion is a valid direction.
            r = ctrlAttitudeTest.mstep(ctrlAttitudeTest.Identity, 0.01 * ctrlAttitudeTest.rpy(0.1, 0, 0));
            testCase.verifyEqual(r, [0.399833354165; 0; 0], "AbsTol", 1e-9);
        end

        function feedForwardGainAboveOneActsAsOne(testCase)
            p1 = ctrlAttitudeTest.params("MC_REF_FF", 1);
            p2 = ctrlAttitudeTest.params("MC_REF_FF", 2);
            [~, s] = ctrlAttitudeTest.step(ctrlAttitudeTest.Identity, ctrlAttitudeTest.Identity);
            r1 = ctrlAttitudeTest.step(ctrlAttitudeTest.Identity, ctrlAttitudeTest.rpy(0.1, 0, 0), "State", s, "P", p1);
            r2 = ctrlAttitudeTest.step(ctrlAttitudeTest.Identity, ctrlAttitudeTest.rpy(0.1, 0, 0), "State", s, "P", p2);
            testCase.verifyEqual(r2, r1);
        end

        function flippedReferenceUsesTheFullAttitudeError(testCase)
            % Setpoint upside down (roll pi) and yawed 0.5 rad while level: the thrust directions are opposite (e_z = -e_z_d), the
            % reduced attitude is undefined and PX4 falls back to the full attitude q_d (qd_red = qd). Mirror.
            r = ctrlAttitudeTest.mstep(ctrlAttitudeTest.Identity, ctrlAttitudeTest.rpy(pi, 0, 0.5));
            testCase.verifyEqual(r, [deg2rad(ctrlAttitudeTest.frozen().MC_ROLLRATE_MAX); 1.97923167404; 0], "AbsTol", 1e-8);
            r = ctrlAttitudeTest.mstep(ctrlAttitudeTest.Identity, ctrlAttitudeTest.rpy(pi, 0, -1.2));
            testCase.verifyEqual(r(1:2), [deg2rad(ctrlAttitudeTest.frozen().MC_ROLLRATE_MAX); -deg2rad(ctrlAttitudeTest.frozen().MC_ROLLRATE_MAX)], "AbsTol", 1e-8);
        end

        function feedForwardLimitOfZeroMeansNoLimit(testCase)
            % PX4 clamps the model feed-forward only when MC_REF_FF_MAX > 0: 0 leaves the full 0.8184 rad/s correction in place.
            p = ctrlAttitudeTest.frozen("MC_REF_FF", 1, "MC_REF_FF_MAX", 0);
            [~, s] = ctrlAttitudeTest.mstep(ctrlAttitudeTest.Identity, ctrlAttitudeTest.Identity, "P", p);
            r = ctrlAttitudeTest.mstep(ctrlAttitudeTest.Identity, ctrlAttitudeTest.rpy(0.1, 0, 0), "State", s, "P", p);
            testCase.verifyEqual(r(1), 0.8253959754, "AbsTol", 1e-8);
        end

        function negativeFeedForwardGainActsAsZero(testCase)
            [~, s] = ctrlAttitudeTest.step(ctrlAttitudeTest.Identity, ctrlAttitudeTest.Identity);
            qsp = ctrlAttitudeTest.rpy(0.1, 0, 0);
            rNeg = ctrlAttitudeTest.step(ctrlAttitudeTest.Identity, qsp, "State", s, "P", ctrlAttitudeTest.params("MC_REF_FF", -1));
            rZero = ctrlAttitudeTest.step(ctrlAttitudeTest.Identity, qsp, "State", s);
            testCase.verifyEqual(rNeg, rZero);
        end

        function slightlyNonUnitCurrentAttitudeIsNormalised(testCase)
            % |q| = 1.0005 is within the input tolerance and must give the same rates as the unit quaternion.
            q = ctrlAttitudeTest.rpy(0.1, -0.2, 0.3);
            qsp = ctrlAttitudeTest.rpy(0.3, 0.1, 0.8);
            rUnit = ctrlAttitudeTest.step(q, qsp);
            rScaled = ctrlAttitudeTest.step(1.0005 * q, qsp);
            testCase.verifyEqual(rScaled, rUnit, "AbsTol", 1e-12);
        end

        function feedForwardIsLimitedByMcRefFfMax(testCase)
            % MC_REF_FF_MAX = 20 deg/s = 0.349 rad/s caps the anticipation (0.818 rad/s) per axis; the P part stays.
            p = ctrlAttitudeTest.frozen("MC_REF_FF", 1, "MC_REF_FF_MAX", 20);
            [~, s] = ctrlAttitudeTest.mstep(ctrlAttitudeTest.Identity, ctrlAttitudeTest.Identity, "P", p);
            r = ctrlAttitudeTest.mstep(ctrlAttitudeTest.Identity, ctrlAttitudeTest.rpy(0.1, 0, 0), "State", s, "P", p);
            pOnly = ctrlAttitudeTest.mstep(ctrlAttitudeTest.Identity, ctrlAttitudeTest.rpy(0.1, 0, 0), "State", s);
            testCase.verifyEqual(r(1) - pOnly(1), 20 * pi / 180, "AbsTol", 1e-9);
        end

        function invalidSetpointIsDropped(testCase)
            % PX4 keeps the last valid reference when the setpoint quaternion is zero or not finite.
            [~, s] = ctrlAttitudeTest.mstep(ctrlAttitudeTest.Identity, ctrlAttitudeTest.rpy(0.1, 0, 0));
            for bad = {zeros(4, 1), [NaN; 0; 0; 0], [Inf; 0; 0; 0], [5e-4; 0; 0; 0]}
                [r, s2] = ctrlAttitudeTest.mstep(ctrlAttitudeTest.Identity, bad{1}, "State", s);
                testCase.verifyEqual(s2, s, "reference untouched");
                testCase.verifyEqual(r, [0.3998333542; 0; 0], "AbsTol", 1e-9, "still tracking the reference");
            end
        end

        function setpointIsNormalised(testCase)
            r1 = ctrlAttitudeTest.step(ctrlAttitudeTest.Identity, ctrlAttitudeTest.rpy(0.1, 0, 0));
            r2 = ctrlAttitudeTest.step(ctrlAttitudeTest.Identity, 3 * ctrlAttitudeTest.rpy(0.1, 0, 0));
            testCase.verifyEqual(r2, r1, "AbsTol", 1e-12);
        end

        function dtIsClampedToTheAllowedRange(testCase)
            [~, s] = ctrlAttitudeTest.step(ctrlAttitudeTest.Identity, ctrlAttitudeTest.Identity);
            qsp = ctrlAttitudeTest.rpy(0.1, 0, 0);
            [~, a] = ctrlAttitudeTest.step(ctrlAttitudeTest.Identity, qsp, "State", s, "Dt", 1e-6);
            [~, b] = ctrlAttitudeTest.step(ctrlAttitudeTest.Identity, qsp, "State", s, "Dt", 0.0002);
            testCase.verifyEqual(a, b, "dt 1 us acts as 200 us");
            [~, a] = ctrlAttitudeTest.step(ctrlAttitudeTest.Identity, qsp, "State", s, "Dt", 1);
            [~, b] = ctrlAttitudeTest.step(ctrlAttitudeTest.Identity, qsp, "State", s, "Dt", 0.02);
            testCase.verifyEqual(a, b, "dt 1 s acts as 20 ms");
        end

        function sameInputsGiveBitIdenticalOutputs(testCase)
            [r1, s1] = ctrlAttitudeTest.step(ctrlAttitudeTest.rpy(0.1, 0, 0), ctrlAttitudeTest.rpy(0.3, 0.1, 0.5), "YawSpeed", 0.1);
            [r2, s2] = ctrlAttitudeTest.step(ctrlAttitudeTest.rpy(0.1, 0, 0), ctrlAttitudeTest.rpy(0.3, 0.1, 0.5), "YawSpeed", 0.1);
            testCase.verifyEqual(r1, r2);
            testCase.verifyEqual(s1, s2);
        end

        function initGivesTheIdentityReferenceNotYetInitialised(testCase)
            s = ctrl.attitudeControlInit(ctrlAttitudeTest.params());
            testCase.verifyEqual(s.q_ref, [1; 0; 0; 0]);
            testCase.verifyEqual(s.omega_correction, zeros(3, 1));
            testCase.verifyEqual(s.omega_command, zeros(3, 1));
            testCase.verifyFalse(s.ref_initialized);
        end

        function badInputIsRejected(testCase)
            p = ctrlAttitudeTest.params();
            s = ctrl.attitudeControlInit(p);
            I = ctrlAttitudeTest.Identity;
            testCase.verifyError(@() ctrl.attitudeControl([1; 0; 0], I, 0, s, p, 0.004), "ctrl:input");
            testCase.verifyError(@() ctrl.attitudeControl([NaN; 0; 0; 0], I, 0, s, p, 0.004), "ctrl:input");
            testCase.verifyError(@() ctrl.attitudeControl([2; 0; 0; 0], I, 0, s, p, 0.004), "ctrl:input", "current attitude must be a unit quaternion");
            testCase.verifyError(@() ctrl.attitudeControl(single(I), I, 0, s, p, 0.004), "ctrl:input");
            testCase.verifyError(@() ctrl.attitudeControl(I, [1; 0; 0], 0, s, p, 0.004), "ctrl:input");
            testCase.verifyError(@() ctrl.attitudeControl(I, I, [0 0], s, p, 0.004), "ctrl:input");
            testCase.verifyError(@() ctrl.attitudeControl(I, I, Inf, s, p, 0.004), "ctrl:input");
            testCase.verifyError(@() ctrl.attitudeControl(I, I, 0, s, p, 0), "ctrl:input");
            testCase.verifyError(@() ctrl.attitudeControl(I, I, 0, s, p, NaN), "ctrl:input");
            bad = s; bad.q_ref = [1; 0; 0];
            testCase.verifyError(@() ctrl.attitudeControl(I, I, 0, bad, p, 0.004), "ctrl:input");
            bad = s; bad.q_ref = complex([1; 0; 0; 0], 1e-9);
            testCase.verifyError(@() ctrl.attitudeControl(I, I, 0, bad, p, 0.004), "ctrl:input");
            bad = s; bad.ref_initialized = 1;
            testCase.verifyError(@() ctrl.attitudeControl(I, I, 0, bad, p, 0.004), "ctrl:input");
            bad = rmfield(s, "omega_command");
            testCase.verifyError(@() ctrl.attitudeControl(I, I, 0, bad, p, 0.004), "ctrl:input");
            testCase.verifyError(@() ctrl.attitudeControl(I, I, 0, s, rmfield(p, "MC_YAW_P"), 0.004), "ctrl:params");
            q = p; q.MC_ROLL_P = NaN;
            testCase.verifyError(@() ctrl.attitudeControl(I, I, 0, s, q, 0.004), "ctrl:params");
            q = p; q.MC_ROLLRATE_MAX = -1;
            testCase.verifyError(@() ctrl.attitudeControl(I, I, 0, s, q, 0.004), "ctrl:params");
            testCase.verifyError(@() ctrl.attitudeControlInit(rmfield(p, "MC_REF_W_N")), "ctrl:params");
        end
    end

    methods (Static, Access = private)
        function q = rpy(roll, pitch, yaw)
            % Test-side ZYX Euler construction (yaw first), quaternion [w x y z]; written out here, independent of src/+frames.
            cr = cos(roll / 2); sr = sin(roll / 2); cp = cos(pitch / 2); sp = sin(pitch / 2); cy = cos(yaw / 2); sy = sin(yaw / 2);
            q = [cr * cp * cy + sr * sp * sy; sr * cp * cy - cr * sp * sy; cr * sp * cy + sr * cp * sy; cr * cp * sy - sr * sp * cy];
        end

        function p = frozen(varargin)
            % Literal PX4 v1.18.0 defaults (src/modules/mc_att_control, mc_rate_control params), independent of config/.
            p = struct("MC_ROLL_P", 4, "MC_PITCH_P", 4, "MC_YAW_P", 2.8, "MC_YAW_WEIGHT", 0.4, ...
                "MC_ROLLRATE_MAX", 220, "MC_PITCHRATE_MAX", 220, "MC_YAWRATE_MAX", 200, ...
                "MC_REF_W_N", 50, "MC_REF_FF", 0, "MC_REF_FF_MAX", 100);
            for k = 1:2:numel(varargin)
                p.(varargin{k}) = varargin{k + 1};
            end
        end

        function [r, s] = mstep(q, qsp, varargin)
            % step with the frozen PX4 defaults unless "P" is given.
            if ~any(strcmp(string(varargin(1:2:end)), "P"))
                varargin = [varargin, {"P", ctrlAttitudeTest.frozen()}];
            end
            [r, s] = ctrlAttitudeTest.step(q, qsp, varargin{:});
        end

        function p = params(varargin)
            p = px4_default_gains().px4_default_gains;
            for k = 1:2:numel(varargin)
                p.(varargin{k}) = varargin{k + 1};
            end
        end

        function [r, s] = step(q, qsp, varargin)
            o = struct("P", ctrlAttitudeTest.params(), "State", [], "YawSpeed", 0, "Dt", ctrlAttitudeTest.Dt);
            for k = 1:2:numel(varargin)
                o.(varargin{k}) = varargin{k + 1};
            end
            if isempty(o.State)
                o.State = ctrl.attitudeControlInit(o.P);
            end
            [r, s] = ctrl.attitudeControl(q, qsp, o.YawSpeed, o.State, o.P, o.Dt);
        end

        function [q, qsp, expected] = generalCases()
            q = [0.96708080882264924 0.192647071783491 0.34356398320281367 0.94216058210194009; ...
                 0.17039296631586978 -0.27412610214392774 -0.27451298657878592 0.1437459362410729; ...
                 0.18867796270120066 -0.006329002358291147 0.068638996644170905 -0.23846189422953493; ...
                 0.011025997820325836 -0.94217935107163753 0.89548595621879723 0.18656491724858965];
            qsp = [0.88687335092920283 0.64606013556248942 0.97677068548623891 0.28109990811042279; ...
                   -0.20602108152101292 0.26780605619361675 0.20327993454519294 0.18131094073073237; ...
                   -0.20401408072685762 -0.14905203127551647 -0.067410978294106652 0.18682793892726454; ...
                   -0.35970714233344658 -0.69904914668114837 -0.0072149976768180199 -0.92369069805202608];
            expected = [-3.1457311478600039 1.786326977067866 0.00040896269669438157 0.30523387522898199; ...
                        -2.6225354560615211 3.839724354387525 -3.1144842060153559 0.76311142470618332; ...
                        -1.9040099686040384 2.692500914729405 -3.4906585039886591 -3.4906585039886591];
        end
    end
end
