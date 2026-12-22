classdef framesEulerTest < matlab.unittest.TestCase
    % frames.radToDeg (issue #99) and frames.quatToEuler (issue #101): ZYX Euler angles of an attitude quaternion for plots, written once in +frames
    % (AGENTS.md rule 8); same convention as PX4 matrix::Euler (Hamilton, w first, yaw-pitch-roll). Expected values are hand calculations.

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, "src")));
        end
    end

    methods (Test)
        function singleAxisRotations(testCase)
            a = 0.3;
            testCase.verifyEqual(frames.quatToEuler([cos(a / 2); sin(a / 2); 0; 0]), [a; 0; 0], "AbsTol", 1e-15, "roll");
            testCase.verifyEqual(frames.quatToEuler([cos(a / 2); 0; sin(a / 2); 0]), [0; a; 0], "AbsTol", 1e-15, "pitch");
            testCase.verifyEqual(frames.quatToEuler([cos(a / 2); 0; 0; sin(a / 2)]), [0; 0; a], "AbsTol", 1e-15, "yaw");
            testCase.verifyEqual(frames.quatToEuler([1; 0; 0; 0]), zeros(3, 1));
        end

        function composedRotationMatchesTheMatrix(testCase)
            % q = Rz(yaw) Ry(pitch) Rx(roll): the DCM of ZYX angles has R31 = -sin(pitch), R32 = cos(pitch) sin(roll)
            roll = 0.4; pitch = -0.25; yaw = 2.5;
            qz = [cos(yaw / 2); 0; 0; sin(yaw / 2)];
            qy = [cos(pitch / 2); 0; sin(pitch / 2); 0];
            qx = [cos(roll / 2); sin(roll / 2); 0; 0];
            q = frames.quatMultiply(qz, frames.quatMultiply(qy, qx));
            angles = frames.quatToEuler(q);
            testCase.verifyEqual(angles, [roll; pitch; yaw], "AbsTol", 1e-14);
            testCase.verifyEqual(angles(3), frames.quatToYaw(q), "AbsTol", 1e-15, "same yaw as quatToYaw");
        end

        function columnsAreIndependent(testCase)
            q = [1 cos(0.1) cos(0.2); 0 sin(0.1) 0; 0 0 sin(0.2); 0 0 0];
            angles = frames.quatToEuler(q);
            testCase.verifyEqual(size(angles), [3 3]);
            testCase.verifyEqual(angles(:, 2), [0.2; 0; 0], "AbsTol", 1e-15);
            testCase.verifyEqual(angles(:, 3), [0; 0.4; 0], "AbsTol", 1e-15);
        end

        function pitchAtTheSingularityIsClamped(testCase)
            q = [cos(pi / 4); 0; sin(pi / 4); 0];   % pitch +90 deg: rounding may push the asin argument past 1
            angles = frames.quatToEuler(q);
            testCase.verifyEqual(angles(2), pi / 2, "AbsTol", 1e-7);
            testCase.verifyTrue(isreal(angles));
        end

        function pitchBeyondOneIsClamped(testCase)
            % A non-unit input can push the asin argument past +-1: without the clamp asin returns a complex number.
            up = frames.quatToEuler([1; 0; 1; 0]); down = frames.quatToEuler([1; 0; -1; 0]);
            testCase.verifyTrue(isreal(up) && isreal(down));
            testCase.verifyEqual([up(2), down(2)], [pi / 2, -pi / 2], "AbsTol", 1e-15);
        end

        function nanStaysNan(testCase)
            angles = frames.quatToEuler([1 NaN 1; 0 0 0; 0 0 0; 0 0 0]);
            testCase.verifyEqual(angles(:, 1), zeros(3, 1));
            testCase.verifyTrue(all(isnan(angles(:, 2))), "a gap stays a gap in all three angles");
            testCase.verifyEqual(angles(:, 3), zeros(3, 1));
        end

        function doubleCoverGivesTheSameAngles(testCase)
            q = [0.9; 0.1; -0.3; 0.2]; q = q / norm(q);
            testCase.verifyEqual(frames.quatToEuler(-q), frames.quatToEuler(q), "AbsTol", 1e-15);
        end

        function inputErrors(testCase)
            testCase.verifyError(@() frames.quatToEuler([1 0 0]), "frames:type");
            testCase.verifyError(@() frames.quatToEuler(single([1; 0; 0; 0])), "frames:type");
        end

        function nearGimbalLockKeepsTheAngles(testCase)
            % pitch 89.9 deg: roll and yaw are ill-conditioned (error ~ eps / cos(pitch) ~ 1e-13) but still recovered
            roll = 0.2; pitch = deg2rad(89.9); yaw = -2.5;
            qz = [cos(yaw / 2); 0; 0; sin(yaw / 2)]; qy = [cos(pitch / 2); 0; sin(pitch / 2); 0]; qx = [cos(roll / 2); sin(roll / 2); 0; 0];
            angles = frames.quatToEuler(frames.quatMultiply(qz, frames.quatMultiply(qy, qx)));
            testCase.verifyEqual(angles, [roll; pitch; yaw], "AbsTol", 1e-9);
        end

        function radToDegKnownValues(testCase)
            testCase.verifyEqual(frames.radToDeg([0 pi/2 pi; -pi 1 2*pi]), [0 90 180; -180 180 / pi 360], "AbsTol", 1e-13);
            testCase.verifyEqual(frames.radToDeg(frames.degToRad(37.5)), 37.5, "AbsTol", 1e-13, "round trip");
            testCase.verifyError(@() frames.radToDeg(1i), "frames:type");
            testCase.verifyError(@() frames.radToDeg("1"), "frames:type");
        end
    end
end
