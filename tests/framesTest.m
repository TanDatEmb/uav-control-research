classdef framesTest < matlab.unittest.TestCase
    % frames: quaternion [w;x;y;z], Hamilton, body->world (ADR-0001 D2, D3). Issue #15.
    % Expected values are hand-computed or analytic; none is produced by the code under test.
    %
    % Tolerances (error analysis, double precision, unit quaternions):
    %   Tight  = 4 eps  : one quaternion product or one rotation of a unit-size vector.
    %   Loose  = 1e-14  : a 3x3 matrix product or a matrix -> quaternion round trip. A 3x3 entry is
    %                     a sum of at most 3 products of entries that each carry <= 4 eps/2 error,
    %                     so <= ~12 eps = 2.7e-15 < 1e-14.

    properties (Constant)
        Tight = 4 * eps;
        Loose = 1e-14;
        C = sqrt(0.5);   % cos(45 deg) = sin(45 deg)
    end

    properties (TestParameter)
        % One quaternion per dominant component, plus 180 deg rotations (w = 0): the four
        % branches of the matrix -> quaternion conversion.
        Branch = struct( ...
            "wDominant", [0.9; 0.1; 0.3; 0.3], "xDominant", [0.1; 0.9; 0.3; 0.3], ...
            "yDominant", [0.1; 0.3; 0.9; 0.3], "zDominant", [0.1; 0.3; 0.3; 0.9], ...
            "xDominantNegative", [0.1; -0.9; 0.3; 0.3], "yDominantNegative", [0.1; 0.3; -0.9; 0.3], ...
            "zDominantNegative", [0.1; 0.3; 0.3; -0.9], "wNegative", [-0.9; 0.1; 0.3; 0.3], ...
            "identity", [1; 0; 0; 0], "halfTurnX", [0; 1; 0; 0], ...
            "halfTurnY", [0; 0; 1; 0], "halfTurnZ", [0; 0; 0; 1]);
    end

    methods (Static)
        function q = randomUnit(n)
            % Seeded (AGENTS rule 9), independent of the global stream.
            stream = RandStream("mt19937ar", "Seed", 15);
            q = randn(stream, 4, n);
            q = q ./ vecnorm(q);
        end
        function d = distanceUpToSign(a, b)
            d = min(norm(a - b), norm(a + b));
        end
    end

    methods (Test)
        % ---- quatMultiply / quatConjugate ------------------------------------------------
        function multiplyMatchesHandComputedProduct(testCase)
            c = testCase.C;
            qz = [c; 0; 0; c];   % +90 deg about z
            qx = [c; c; 0; 0];   % +90 deg about x
            % scalar c*c - 0 = 0.5; vector c*[c 0 0] + c*[0 0 c] + [0 0 c] x [c 0 0] = [.5 .5 .5]
            testCase.verifyEqual(frames.quatMultiply(qz, qx), [0.5; 0.5; 0.5; 0.5], "AbsTol", testCase.Tight);
            % reversed order: cross term changes sign -> [.5 .5 -.5 .5] with the same scalar part
            testCase.verifyEqual(frames.quatMultiply(qx, qz), [0.5; 0.5; -0.5; 0.5], "AbsTol", testCase.Tight);
        end

        function multiplyByConjugateGivesIdentity(testCase)
            q = framesTest.randomUnit(1000);
            for k = 1:size(q, 2)
                testCase.verifyEqual(frames.quatMultiply(q(:, k), frames.quatConjugate(q(:, k))), ...
                    [1; 0; 0; 0], "AbsTol", testCase.Tight);
            end
        end

        function conjugateNegatesVectorPart(testCase)
            testCase.verifyEqual(frames.quatConjugate([1; 2; 3; 4]), [1; -2; -3; -4]);
        end

        function multiplyRejectsWrongSize(testCase)
            testCase.verifyError(@() frames.quatMultiply([1; 0; 0], [1; 0; 0; 0]), "frames:size");
            testCase.verifyError(@() frames.quatMultiply([1; 0; 0; 0], ones(4, 2)), "frames:size");
        end

        % ---- quatNormalize ---------------------------------------------------------------
        function normalizeGivesUnitLengthSameDirection(testCase)
            testCase.verifyEqual(frames.quatNormalize([2; 0; 0; 0]), [1; 0; 0; 0]);
            testCase.verifyEqual(frames.quatNormalize([1; 2; 2; 4]), [1; 2; 2; 4] / 5, "AbsTol", testCase.Tight);
        end

        function normalizeRejectsZeroAndNonFinite(testCase)
            testCase.verifyError(@() frames.quatNormalize([0; 0; 0; 0]), "frames:zeroNorm");
            testCase.verifyError(@() frames.quatNormalize([NaN; 0; 0; 1]), "frames:nonfinite");
        end

        % ---- quatToDcm -------------------------------------------------------------------
        function dcmIsRotationMatrix(testCase)
            q = framesTest.randomUnit(1000);
            for k = 1:size(q, 2)
                R = frames.quatToDcm(q(:, k));
                testCase.verifyEqual(R' * R, eye(3), "AbsTol", testCase.Loose);
                testCase.verifyEqual(det(R), 1, "AbsTol", testCase.Loose);
            end
        end

        function dcmOfQuarterTurnAboutDownMapsForwardToEast(testCase)
            % NED/FRD: +90 deg about z (down) turns body x (forward) from north to east (world y).
            c = testCase.C;
            R = frames.quatToDcm([c; 0; 0; c]);
            testCase.verifyEqual(R * [1; 0; 0], [0; 1; 0], "AbsTol", testCase.Tight);
            testCase.verifyEqual(frames.quatToDcm([1; 0; 0; 0]), eye(3));
        end

        % ---- dcmToQuat -------------------------------------------------------------------
        function dcmToQuatRoundTripsEveryBranch(testCase, Branch)
            q = Branch / norm(Branch);
            back = frames.dcmToQuat(frames.quatToDcm(q));
            testCase.verifyLessThan(framesTest.distanceUpToSign(back, q), testCase.Loose);
            testCase.verifyGreaterThanOrEqual(back(1), 0, "canonical sign: w >= 0");
        end

        function dcmToQuatRoundTripsRandomQuaternions(testCase)
            q = framesTest.randomUnit(1000);
            for k = 1:size(q, 2)
                back = frames.dcmToQuat(frames.quatToDcm(q(:, k)));
                testCase.verifyLessThan(framesTest.distanceUpToSign(back, q(:, k)), testCase.Loose);
                testCase.verifyGreaterThanOrEqual(back(1), 0, "canonical sign: w >= 0");
            end
        end

        function dcmToQuatRejectsWrongSize(testCase)
            testCase.verifyError(@() frames.dcmToQuat(eye(4)), "frames:size");
        end

        % ---- rotateBodyToWorld / rotateWorldToBody ---------------------------------------
        function rotateMatchesHandComputedVectors(testCase)
            c = testCase.C;
            % +90 deg about x (forward): body z (down) -> world -y (up in NED = -z; here y -> z, z -> -y)
            testCase.verifyEqual(frames.rotateBodyToWorld([c; c; 0; 0], [0; 0; 1]), [0; -1; 0], "AbsTol", testCase.Tight);
            testCase.verifyEqual(frames.rotateWorldToBody([c; c; 0; 0], [0; -1; 0]), [0; 0; 1], "AbsTol", testCase.Tight);
        end

        function rotateEqualsQuaternionSandwichProduct(testCase)
            % Independent route: q (x) [0; v] (x) conj(q).
            q = framesTest.randomUnit(200);
            v = [0.3; -1.2; 2.5];
            for k = 1:size(q, 2)
                s = frames.quatMultiply(frames.quatMultiply(q(:, k), [0; v]), frames.quatConjugate(q(:, k)));
                testCase.verifyEqual(frames.rotateBodyToWorld(q(:, k), v), s(2:4), "AbsTol", testCase.Loose);
            end
        end

        function rotateRoundTripsAndKeepsLength(testCase)
            q = framesTest.randomUnit(200);
            v = [0.3; -1.2; 2.5];
            for k = 1:size(q, 2)
                w = frames.rotateBodyToWorld(q(:, k), v);
                testCase.verifyEqual(frames.rotateWorldToBody(q(:, k), w), v, "AbsTol", testCase.Loose);
                testCase.verifyEqual(norm(w), norm(v), "AbsTol", testCase.Loose);
            end
        end

        % ---- quatDerivative --------------------------------------------------------------
        function derivativeMatchesAnalyticConstantRateRotation(testCase)
            % q(t) = [cos(r t/2); a sin(r t/2)], omega = r a  =>  dq/dt = r/2 [-sin; a cos].
            a = [1; 2; 2] / 3;
            r = 2;
            t = 0.7;
            q = [cos(r*t/2); a * sin(r*t/2)];
            expected = r / 2 * [-sin(r*t/2); a * cos(r*t/2)];
            testCase.verifyEqual(frames.quatDerivative(q, r * a), expected, "AbsTol", testCase.Loose);
        end

        function derivativeUsesBodyRateOnTheRight(testCase)
            % q0 = +90 deg about x, body rate r about z. q0 (x) [0 0 0 r] = r [0 0 -s c] (hand-computed);
            % a world-rate (left) product would give +s: this test tells them apart.
            c = testCase.C;
            r = 3;
            testCase.verifyEqual(frames.quatDerivative([c; c; 0; 0], [0; 0; r]), ...
                r / 2 * [0; 0; -c; c], "AbsTol", testCase.Tight);
        end

        % ---- quatAlignSign ---------------------------------------------------------------
        function alignSignPicksTheCloserSign(testCase)
            ref = [1; 0; 0; 0];
            testCase.verifyEqual(frames.quatAlignSign([-0.6; 0.8; 0; 0], ref), [0.6; -0.8; 0; 0]);
            testCase.verifyEqual(frames.quatAlignSign([0.6; 0.8; 0; 0], ref), [0.6; 0.8; 0; 0]);
            % exactly orthogonal: ||q - ref|| = ||q + ref||, keep q
            testCase.verifyEqual(frames.quatAlignSign([0; 1; 0; 0], ref), [0; 1; 0; 0]);
        end

        function alignSignHandlesSeries(testCase)
            ref = [0; 0; 0; 1];
            q = [1 1 1; 0 0 0; 0 0 0; 1 -1 0.5] ./ [sqrt(2) sqrt(2) sqrt(1.25)];
            aligned = frames.quatAlignSign(q, ref);          % 4xN against 4x1
            testCase.verifyEqual(aligned(4, :) >= 0, true(1, 3));
            testCase.verifyEqual(frames.quatAlignSign(q, repmat(ref, 1, 3)), aligned);   % 4xN against 4xN
            testCase.verifyEqual(abs(aligned), abs(q));
        end

        function alignSignRejectsWrongSize(testCase)
            testCase.verifyError(@() frames.quatAlignSign(ones(3, 2), [1; 0; 0; 0]), "frames:size");
            testCase.verifyError(@() frames.quatAlignSign(ones(4, 2), ones(4, 3)), "frames:size");
        end
    end
end
