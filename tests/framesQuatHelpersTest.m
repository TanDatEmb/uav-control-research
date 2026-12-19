classdef framesQuatHelpersTest < matlab.unittest.TestCase
    % frames.quatFromTwoVectors and frames.quatFromRotationVector (issue #53): the two rotation constructions the
    % attitude controller needs, written once in +frames (AGENTS.md rule 8). Mirror PX4 v1.18.0 matrix::Quaternion
    % (vector pair constructor, AxisAngle constructor). Expected values are hand calculations.

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, "src")));
        end
    end

    methods (Test)
        function rotationVectorKnownValues(testCase)
            testCase.verifyEqual(frames.quatFromRotationVector([0; 0; 0]), [1; 0; 0; 0]);
            testCase.verifyEqual(frames.quatFromRotationVector([0.2; 0; 0]), [cos(0.1); sin(0.1); 0; 0], "AbsTol", 1e-15);
            testCase.verifyEqual(frames.quatFromRotationVector([0; -pi; 0]), [cos(pi / 2); 0; -sin(pi / 2); 0], "AbsTol", 1e-15);
            v = [0.3; -0.2; 0.5];
            q = frames.quatFromRotationVector(v);
            testCase.verifyEqual(norm(q), 1, "AbsTol", 1e-15);
            testCase.verifyEqual(2 * acos(q(1)), norm(v), "AbsTol", 1e-14, "angle is the vector norm");
            testCase.verifyEqual(q(2:4) / norm(q(2:4)), v / norm(v), "AbsTol", 1e-14, "axis is the vector direction");
        end

        function rotationVectorBelowTheThresholdIsIdentity(testCase)
            % PX4 AxisAngle: angle < 1e-10 -> identity; 2e-10 is a real rotation.
            testCase.verifyEqual(frames.quatFromRotationVector([5e-11; 0; 0]), [1; 0; 0; 0]);
            q = frames.quatFromRotationVector([2e-10; 0; 0]);
            testCase.verifyEqual(q(2), 1e-10, "RelTol", 1e-9);
        end

        function twoVectorsShortestArc(testCase)
            testCase.verifyEqual(frames.quatFromTwoVectors([0; 0; 1], [1; 0; 0]), [cos(pi / 4); 0; sin(pi / 4); 0], "AbsTol", 1e-15, ...
                "z to x: 90 degrees about +y");
            testCase.verifyEqual(frames.quatFromTwoVectors([0; 0; 1], [0; 0; 5]), [1; 0; 0; 0], "AbsTol", 1e-15, "parallel: identity");
            q = frames.quatFromTwoVectors([0; 0; 1], [0; -sin(0.5); cos(0.5)]);
            testCase.verifyEqual(q, [cos(0.25); sin(0.25); 0; 0], "AbsTol", 1e-15, "tilt about +x by 0.5 rad");
            testCase.verifyEqual(frames.rotateBodyToWorld(q, [0; 0; 1]), [0; -sin(0.5); cos(0.5)], "AbsTol", 1e-15);
        end

        function twoVectorsOppositeUsesTheLeastAlignedAxis(testCase)
            % PX4: for opposite vectors the rotation axis is src x (unit axis of the smallest |src| component).
            q = frames.quatFromTwoVectors([0; 0; 1], [0; 0; -1]);
            % src = (0 0 1): |src| = (0 0 1), x and y tie so the else-branch picks y (0 1 0); axis = src x (0 1 0) = (-1 0 0).
            testCase.verifyEqual(q, [0; -1; 0; 0], "AbsTol", 1e-15, "z to -z: 180 degrees about -x");
            q = frames.quatFromTwoVectors([1; 0; 0], [-1; 0; 0]);
            testCase.verifyEqual(norm(q), 1, "AbsTol", 1e-15);
            testCase.verifyEqual(q, [0; 0; -1; 0], "AbsTol", 1e-15, "x to -x: |src| = (1 0 0), axis from z: src x (0 0 1) = (0 -1 0)");
            testCase.verifyEqual(frames.rotateBodyToWorld(q, [1; 0; 0]), [-1; 0; 0], "AbsTol", 1e-15);
        end

        function twoVectorsOppositeTieBreaksTowardsZ(testCase)
            % PX4 uses strict "<" in the axis choice: |src| = (1 2 1) ties in x and z, so z is taken, axis src x z = (2 -1 0).
            q = frames.quatFromTwoVectors([1; 2; 1], [-1; -2; -1]);
            testCase.verifyEqual(q, [0; 2; -1; 0] / sqrt(5), "AbsTol", 1e-15);
            % |src| = (1 1 2): x and y tie, x is not smaller than y, so y is compared with z: y < z picks y; axis src x y = (-2 0 1).
            q = frames.quatFromTwoVectors([1; 1; 2], [-1; -1; -2]);
            testCase.verifyEqual(q, [0; -2; 0; 1] / sqrt(5), "AbsTol", 1e-15);
        end

        function smallNonUnitVectorsDoNotTriggerTheOppositeBranch(testCase)
            % 135 degrees apart with lengths 1e-3: |src x dst| = 1e-6 < 1e-5 would look "opposite" without normalisation.
            q = frames.quatFromTwoVectors([0; 0; 1e-3], [1e-3; 0; -1e-3]);
            expected = frames.quatFromTwoVectors([0; 0; 1], [1; 0; -1]);
            testCase.verifyEqual(q, expected, "AbsTol", 1e-15);
            testCase.verifyGreaterThan(q(1), 0.3, "a 135 degree rotation, w = cos(67.5 deg)");
            testCase.verifyEqual(frames.quatFromTwoVectors([0; 0; 1e200], [1e200; 0; 1e200]), ...
                frames.quatFromTwoVectors([0; 0; 1], [1; 0; 1]), "AbsTol", 1e-15, "huge vectors");
        end

        function twoVectorsNeedNoNormalisation(testCase)
            a = frames.quatFromTwoVectors([0; 0; 2], [3; 0; 0]);
            b = frames.quatFromTwoVectors([0; 0; 1], [1; 0; 0]);
            testCase.verifyEqual(a, b, "AbsTol", 1e-15);
        end

        function canonicalMakesTheScalarNonNegative(testCase)
            testCase.verifyEqual(frames.quatCanonical([0.5; 0.1; -0.2; 0.3]), [0.5; 0.1; -0.2; 0.3]);
            testCase.verifyEqual(frames.quatCanonical([-0.5; 0.1; -0.2; 0.3]), [0.5; -0.1; 0.2; -0.3]);
            testCase.verifyEqual(frames.quatCanonical([1; 0; 0; 0]), [1; 0; 0; 0]);
            testCase.verifyEqual(frames.quatCanonical([-1e-6; 0.6; 0; 0.8]), [1e-6; -0.6; 0; -0.8], ...
                "w = -1e-6 is above FLT_EPSILON (1.19e-7) and decides: flips by w");
        end

        function canonicalSkipsComponentsAtOrBelowFltEpsilon(testCase)
            % PX4: the first component with abs(q(i)) > FLT_EPSILON decides; a scalar part below it (a half turn) is skipped.
            testCase.verifyEqual(frames.quatCanonical([-1e-8; 1; 0; 0]), [-1e-8; 1; 0; 0], "x > 0 decides, unchanged");
            testCase.verifyEqual(frames.quatCanonical([-1e-8; -1; 0; 0]), [1e-8; 1; 0; 0], "x < 0 decides, flipped");
            testCase.verifyEqual(frames.quatCanonical([1e-8; -1; 0; 0]), [-1e-8; 1; 0; 0], "w > 0 but tiny: x decides");
            testCase.verifyEqual(frames.quatCanonical([6.1e-17; 1; 0; 0]), [6.1e-17; 1; 0; 0], "the roll pi case");
            testCase.verifyEqual(frames.quatCanonical([0; 1e-8; 0; -1]), [0; -1e-8; 0; 1], "x also below FLT_EPSILON: z decides");
            testCase.verifyEqual(frames.quatCanonical([0; 0; -0.3; 0.2]), [0; 0; 0.3; -0.2], "y decides");
            f = double(eps("single"));
            testCase.verifyEqual(frames.quatCanonical([-f; 1; 0; 0]), [-f; 1; 0; 0], "exactly FLT_EPSILON is not above it");
            testCase.verifyEqual(frames.quatCanonical([-2 * f; 1; 0; 0]), [2 * f; -1; 0; 0], "twice FLT_EPSILON is");
            testCase.verifyEqual(frames.quatCanonical([0; 0; 0; 0]), [0; 0; 0; 0], "nothing above FLT_EPSILON: unchanged");
            testCase.verifyEqual(frames.quatCanonical([-1e-8; 1e-8; 0; 0]), [-1e-8; 1e-8; 0; 0], "all below: unchanged");
        end

        function canonicalGivesOneResultForQAndMinusQ(testCase)
            for q = {[0; 0; 0; 1], [0; 0; 2; 1] / sqrt(5), [0; 3; -1; 2] / sqrt(14), [0; 1; 0; 0], [-1e-8; 0.6; 0; 0.8], [0.3; -0.4; 0.5; 0.1]}
                testCase.verifyEqual(frames.quatCanonical(q{1}), frames.quatCanonical(-q{1}));
            end
        end

        function scaleYawMixesTheYawPartOfTheDeltaQuaternion(testCase)
            % PX4 update(): qd = qd_red * [cos(w acos(q_w)), 0, 0, sin(w asin(q_z))] with both clamped to [-1, 1].
            qYaw = [cos(0.5); 0; 0; sin(0.5)];
            testCase.verifyEqual(frames.quatScaleYaw(qYaw, 0.4), [cos(0.2); 0; 0; sin(0.2)], "AbsTol", 1e-15);
            testCase.verifyEqual(frames.quatScaleYaw(qYaw, 1), qYaw, "AbsTol", 1e-15);
            testCase.verifyEqual(frames.quatScaleYaw(qYaw, 0), [1; 0; 0; 0], "AbsTol", 1e-15);
            % tilt components are ignored, only w and z enter
            testCase.verifyEqual(frames.quatScaleYaw([cos(0.5); 0.3; -0.2; sin(0.5)], 0.4), [cos(0.2); 0; 0; sin(0.2)], "AbsTol", 1e-15);
            % out-of-range w, z (rounding) are clamped like PX4 constrain()
            testCase.verifyEqual(frames.quatScaleYaw([1 + 1e-12; 0; 0; -1 - 1e-12], 0.4), [cos(0.4 * 0); 0; 0; sin(-0.4 * pi / 2)], "AbsTol", 1e-15);
        end

        function bodyZYawLevelIsAPureYaw(testCase)
            for yaw = [0 0.3 -2.5 3.1]
                testCase.verifyEqual(frames.quatFromBodyZYaw([0; 0; 1], yaw), [cos(yaw / 2); 0; 0; sin(yaw / 2)], "AbsTol", 1e-15);
            end
            testCase.verifyEqual(frames.quatFromBodyZYaw([0; 0; 5], 0.3), frames.quatFromBodyZYaw([0; 0; 1], 0.3), "AbsTol", 1e-15, ...
                "body_z need not be a unit vector");
        end

        function bodyZYawBuildsTheFrameOfTheThrustAxis(testCase)
            % Body z is the given direction and body x stays in the vertical plane of the yaw heading, nose first.
            bz = [0.3; -0.2; 0.8];
            yaw = 1.1;
            q = frames.quatFromBodyZYaw(bz, yaw);
            testCase.verifyEqual(norm(q), 1, "AbsTol", 1e-15);
            testCase.verifyEqual(frames.rotateBodyToWorld(q, [0; 0; 1]), bz / norm(bz), "AbsTol", 1e-15);
            x = frames.rotateBodyToWorld(q, [1; 0; 0]);
            testCase.verifyEqual(dot(x, [-sin(yaw); cos(yaw); 0]), 0, "AbsTol", 1e-15);
            testCase.verifyGreaterThan(dot(x, [cos(yaw); sin(yaw); 0]), 0);
            % inverted: the nose still points to the yaw heading
            q = frames.quatFromBodyZYaw([0.1; 0; -1], yaw);
            x = frames.rotateBodyToWorld(q, [1; 0; 0]);
            testCase.verifyGreaterThan(dot(x, [cos(yaw); sin(yaw); 0]), 0);
            testCase.verifyEqual(frames.rotateBodyToWorld(q, [0; 0; 1]), [0.1; 0; -1] / norm([0.1; 0; -1]), "AbsTol", 1e-15);
        end

        function bodyZYawCorners(testCase)
            % Thrust in the horizontal plane: body x points down. Zero vector: level (PX4 sets body_z(3) = 1).
            q = frames.quatFromBodyZYaw([-1; 0; 0], 0.3);
            testCase.verifyEqual(frames.rotateBodyToWorld(q, [1; 0; 0]), [0; 0; 1], "AbsTol", 1e-15);
            testCase.verifyEqual(frames.rotateBodyToWorld(q, [0; 0; 1]), [-1; 0; 0], "AbsTol", 1e-15);
            q = frames.quatFromBodyZYaw([0; 1; 5e-7], 0);
            testCase.verifyEqual(frames.rotateBodyToWorld(q, [1; 0; 0]), [0; 0; 1], "AbsTol", 1e-6, "|body_z(3)| < 1e-6");
            testCase.verifyEqual(norm(q), 1, "AbsTol", 1e-15, "unit although body x is then not exactly normal to body z");
            testCase.verifyEqual(frames.quatFromBodyZYaw([0; 0; 0], 0.3), [cos(0.15); 0; 0; sin(0.15)], "AbsTol", 1e-15);
            testCase.verifyEqual(frames.quatFromBodyZYaw([1e-4; 0; 0], 0), [1; 0; 0; 0], "AbsTol", 1e-4, ...
                "squared norm below FLT_EPSILON counts as zero");
        end

        function yawOfAQuaternion(testCase)
            testCase.verifyEqual(frames.quatToYaw([1; 0; 0; 0]), 0);
            for yaw = [0.3 -2.5 3.1]
                testCase.verifyEqual(frames.quatToYaw([cos(yaw / 2); 0; 0; sin(yaw / 2)]), yaw, "AbsTol", 1e-15);
                testCase.verifyEqual(frames.quatToYaw(-[cos(yaw / 2); 0; 0; sin(yaw / 2)]), yaw, "AbsTol", 1e-15);
            end
            % ZYX Euler angles: the yaw is independent of roll and pitch
            cr = cos(0.2); sr = sin(0.2); cp = cos(-0.15); sp = sin(-0.15); cy = cos(0.55); sy = sin(0.55);
            q = [cr * cp * cy + sr * sp * sy; sr * cp * cy - cr * sp * sy; cr * sp * cy + sr * cp * sy; cr * cp * sy - sr * sp * cy];
            testCase.verifyEqual(frames.quatToYaw(q), 1.1, "AbsTol", 1e-15);
        end

        function badYawHelperInputIsRejected(testCase)
            testCase.verifyError(@() frames.quatFromBodyZYaw([0; 0], 0), "frames:size");
            testCase.verifyError(@() frames.quatFromBodyZYaw([0; 0; NaN], 0), "frames:nonfinite");
            testCase.verifyError(@() frames.quatFromBodyZYaw([0; 0; 1], NaN), "frames:nonfinite");
            testCase.verifyError(@() frames.quatFromBodyZYaw([0; 0; 1], [0 0]), "frames:size");
            testCase.verifyError(@() frames.quatFromBodyZYaw(single([0; 0; 1]), 0), "frames:type");
            testCase.verifyError(@() frames.quatToYaw([1; 0; 0]), "frames:size");
            testCase.verifyError(@() frames.quatToYaw([NaN; 0; 0; 0]), "frames:nonfinite");
            testCase.verifyError(@() frames.quatToYaw(single([1; 0; 0; 0])), "frames:type");
        end

        function badInputIsRejected(testCase)
            testCase.verifyError(@() frames.quatFromRotationVector([1; 2]), "frames:size");
            testCase.verifyError(@() frames.quatFromRotationVector([1; NaN; 0]), "frames:nonfinite");
            testCase.verifyError(@() frames.quatFromTwoVectors([0; 0; 1], [1; 0]), "frames:size");
            testCase.verifyError(@() frames.quatFromTwoVectors([0; 0; 0], [1; 0; 0]), "frames:zeroNorm");
            testCase.verifyError(@() frames.quatFromTwoVectors([1; 0; 0], [Inf; 0; 0]), "frames:nonfinite");
            testCase.verifyError(@() frames.quatCanonical([1; 0; 0]), "frames:size");
            testCase.verifyError(@() frames.quatCanonical([NaN; 0; 0; 0]), "frames:nonfinite");
            testCase.verifyError(@() frames.quatScaleYaw([1; 0; 0], 0.4), "frames:size");
            testCase.verifyError(@() frames.quatScaleYaw([1; 0; 0; 0], NaN), "frames:nonfinite");
            testCase.verifyError(@() frames.quatScaleYaw([1; 0; 0; 0], single(0.4)), "frames:type");
            testCase.verifyError(@() frames.quatScaleYaw([1; 0; 0; 0], 1i), "frames:type");
            testCase.verifyError(@() frames.quatScaleYaw([1; 0; 0; 0], [0.4 0.4]), "frames:size");
        end
    end
end
