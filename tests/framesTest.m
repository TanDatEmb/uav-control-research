classdef framesTest < matlab.unittest.TestCase
    % frames: quaternion [w;x;y;z], Hamilton, body->world (ADR-0001 D2, D3). Issue #15.
    % Expected values are hand-computed or analytic; none is produced by the code under test.
    %
    % Tolerances come from rounding-error bounds (unit-size inputs, eps = 2.2e-16); the largest
    % error measured over 50 seeds x 1000 samples is given next to each bound.
    %   Tight  = 4 eps   one quaternion product or one rotation of a unit-size vector (hand cases).
    %   Matrix = 12 eps  a 3x3 entry of R'*R or det(R): R entries carry <= ~2 eps, a sum of <= 3
    %                    products of them gives <= ~12 eps. Measured: 7.0 eps (R'*R), 6.5 eps (det).
    %   Back   = 8 eps   dcmToQuat(quatToDcm(q)): <= 3 eps on R differences, divisor s >= 2.
    %                    Measured: 2.0 eps.
    %   Deriv  = 8 eps   0.5 * (one product of unit q with |omega| = 2): <= 4 terms of size <= 2.
    %                    Measured: 0.5 eps.
    %   Rot    = 20 eps*|v|  two rotations, each <= 3 * 3 eps relative error, or one rotation
    %                    compared with the quaternion sandwich route. Measured: 6.7 eps*|v| (round trip), 3.1 eps*|v| (sandwich).

    properties (Constant)
        Tight = 4 * eps;
        Matrix = 12 * eps;
        Back = 8 * eps;
        Deriv = 8 * eps;
        Vector = [0.3; -1.2; 2.5];
        C = sqrt(0.5);   % cos(45 deg) = sin(45 deg)
    end

    properties (TestParameter)
        % Each component dominant in turn (positive and negative, distinct off-dominant values so a
        % swapped component shows up), w < 0, identity, and 180 deg turns (w = 0) about the axes and
        % about an oblique axis: every branch of the matrix -> quaternion conversion.
        Branch = struct( ...
            "wDominant", [0.9; 0.1; 0.3; 0.2], "xDominant", [0.1; 0.9; 0.3; 0.2], ...
            "yDominant", [0.1; 0.3; 0.9; 0.2], "zDominant", [0.1; 0.3; 0.2; 0.9], ...
            "xDominantNegative", [0.1; -0.9; 0.3; 0.2], "yDominantNegative", [0.1; 0.3; -0.9; 0.2], ...
            "zDominantNegative", [0.1; 0.3; 0.2; -0.9], "wNegative", [-0.9; 0.1; 0.3; 0.2], ...
            "identity", [1; 0; 0; 0], "halfTurnX", [0; 1; 0; 0], ...
            "halfTurnY", [0; 0; 1; 0], "halfTurnZ", [0; 0; 0; 1], ...
            "halfTurnOblique", [0; 1; -2; 3], ...
            "tieAllEqual", [0.5; 0.5; 0.5; 0.5], "tieVectorOnly", [0; 1; 1; 1], ...
            "nearHalfTurn", [-1e-15; 1; 0; 0]);
    end

    methods (Static)
        function q = randomUnit(n)
            % Seed from the scenario config (AGENTS rule 9), independent of the global stream.
            entries = scenario_default();
            stream = RandStream("mt19937ar", "Seed", entries.scenario_default.seed);
            q = randn(stream, 4, n);
            q = q ./ vecnorm(q);
        end
        function d = distanceUpToSign(a, b)
            d = min(norm(a - b), norm(a + b));
        end
        function tol = rotationTolerance(v)
            tol = 20 * eps * norm(v);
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

        function multiplyRejectsBadInput(testCase)
            testCase.verifyError(@() frames.quatMultiply([1; 0; 0], [1; 0; 0; 0]), "frames:size");
            testCase.verifyError(@() frames.quatMultiply([1; 0; 0; 0], ones(4, 2)), "frames:size");
            testCase.verifyError(@() frames.quatMultiply(single([1; 0; 0; 0]), [1; 0; 0; 0]), "frames:type");
            testCase.verifyError(@() frames.quatMultiply([1; 0; 0; NaN], [1; 0; 0; 0]), "frames:nonfinite");
        end

        function everyQuaternionArgumentRejectsBadInput(testCase)
            % Each public function, each quaternion argument: size, class, complex, non-finite.
            good = [1; 0; 0; 0];
            v = [1; 2; 3];
            calls = {@(q) frames.quatConjugate(q), @(q) frames.quatNormalize(q), ...
                @(q) frames.quatToDcm(q), @(q) frames.quatMultiply(q, good), ...
                @(q) frames.quatMultiply(good, q), @(q) frames.rotateBodyToWorld(q, v), ...
                @(q) frames.rotateWorldToBody(q, v), @(q) frames.quatDerivative(q, v)};
            bad = {ones(3, 1), "frames:size"; [1 0 0 0], "frames:size"; single(good), "frames:type"; ...
                [1; 0; 0; 1i], "frames:type"; [1; 0; 0; NaN], "frames:nonfinite"; ...
                [1; Inf; 0; 0], "frames:nonfinite"};
            for c = 1:numel(calls)
                for b = 1:size(bad, 1)
                    testCase.verifyError(@() calls{c}(bad{b, 1}), bad{b, 2}, ...
                        sprintf("call %d, bad input %d", c, b));
                end
            end
        end

        function everyVectorArgumentRejectsBadInput(testCase)
            q = [1; 0; 0; 0];
            calls = {@(v) frames.rotateBodyToWorld(q, v), @(v) frames.rotateWorldToBody(q, v), ...
                @(v) frames.quatDerivative(q, v)};
            bad = {[1 2 3], "frames:size"; [1; 2; 3; 4], "frames:size"; single([1; 2; 3]), "frames:type"; ...
                [1; 2; 3i], "frames:type"; [1; NaN; 3], "frames:nonfinite"; [Inf; 2; 3], "frames:nonfinite"};
            for c = 1:numel(calls)
                for b = 1:size(bad, 1)
                    testCase.verifyError(@() calls{c}(bad{b, 1}), bad{b, 2}, ...
                        sprintf("call %d, bad input %d", c, b));
                end
            end
        end

        % ---- quatNormalize ---------------------------------------------------------------
        function normalizeGivesUnitLengthSameDirection(testCase)
            testCase.verifyEqual(frames.quatNormalize([2; 0; 0; 0]), [1; 0; 0; 0]);
            testCase.verifyEqual(frames.quatNormalize([-1; 2; -2; 4]), [-1; 2; -2; 4] / 5, "AbsTol", testCase.Tight);   % sign kept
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
                testCase.verifyEqual(R' * R, eye(3), "AbsTol", testCase.Matrix);
                testCase.verifyEqual(det(R), 1, "AbsTol", testCase.Matrix);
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
        function dcmToQuatMatchesHandConstructedMatrices(testCase)
            c = testCase.C;
            Rz90 = [0 -1 0; 1 0 0; 0 0 1];       % +90 deg about z, written by hand
            testCase.verifyEqual(frames.dcmToQuat(Rz90), [c; 0; 0; c], "AbsTol", testCase.Tight);
            Rx180 = diag([1 -1 -1]);             % 180 deg about x
            testCase.verifyEqual(frames.dcmToQuat(Rx180), [0; 1; 0; 0], "AbsTol", testCase.Tight);
        end

        function dcmToQuatRoundTripsEveryBranch(testCase, Branch)
            q = Branch / norm(Branch);
            back = frames.dcmToQuat(frames.quatToDcm(q));
            testCase.verifyLessThan(framesTest.distanceUpToSign(back, q), testCase.Back);
            testCase.verifyGreaterThanOrEqual(back(1), 0, "canonical sign: w >= 0");
        end

        function dcmToQuatRoundTripsRandomQuaternions(testCase)
            q = framesTest.randomUnit(1000);
            for k = 1:size(q, 2)
                back = frames.dcmToQuat(frames.quatToDcm(q(:, k)));
                testCase.verifyLessThan(framesTest.distanceUpToSign(back, q(:, k)), testCase.Back);
                testCase.verifyGreaterThanOrEqual(back(1), 0, "canonical sign: w >= 0");
            end
        end

        function dcmToQuatRejectsBadInput(testCase)
            testCase.verifyError(@() frames.dcmToQuat(eye(4)), "frames:size");
            testCase.verifyError(@() frames.dcmToQuat(single(eye(3))), "frames:type");
            testCase.verifyError(@() frames.dcmToQuat(eye(3) + 1i * eye(3)), "frames:type");
            testCase.verifyError(@() frames.dcmToQuat([eye(2) [0; 0]; 0 0 NaN]), "frames:nonfinite");
        end

        % ---- rotateBodyToWorld / rotateWorldToBody ---------------------------------------
        function rotateMatchesHandComputedVectors(testCase)
            c = testCase.C;
            % +90 deg about x (forward): body y -> world z, body z (down) -> world -y (west)
            testCase.verifyEqual(frames.rotateBodyToWorld([c; c; 0; 0], [0; 0; 1]), [0; -1; 0], "AbsTol", testCase.Tight);
            testCase.verifyEqual(frames.rotateWorldToBody([c; c; 0; 0], [0; -1; 0]), [0; 0; 1], "AbsTol", testCase.Tight);
        end

        function rotateEqualsQuaternionSandwichProduct(testCase)
            % Independent route: q (x) [0; v] (x) conj(q).
            q = framesTest.randomUnit(200);
            v = testCase.Vector;
            for k = 1:size(q, 2)
                s = frames.quatMultiply(frames.quatMultiply(q(:, k), [0; v]), frames.quatConjugate(q(:, k)));
                testCase.verifyEqual(frames.rotateBodyToWorld(q(:, k), v), s(2:4), ...
                    "AbsTol", framesTest.rotationTolerance(v));
            end
        end

        function rotateRoundTripsAndKeepsLength(testCase)
            q = framesTest.randomUnit(200);
            v = testCase.Vector;
            tol = framesTest.rotationTolerance(v);
            for k = 1:size(q, 2)
                w = frames.rotateBodyToWorld(q(:, k), v);
                testCase.verifyEqual(frames.rotateWorldToBody(q(:, k), w), v, "AbsTol", tol);
                testCase.verifyEqual(norm(w), norm(v), "AbsTol", tol);
            end
        end

        function rotateRejectsBadVector(testCase)
            q = [1; 0; 0; 0];
            testCase.verifyError(@() frames.rotateBodyToWorld(q, [1; 2]), "frames:size");
            testCase.verifyError(@() frames.rotateBodyToWorld(q, [1; 2; NaN]), "frames:nonfinite");
            testCase.verifyError(@() frames.rotateWorldToBody(q, single([1; 2; 3])), "frames:type");
            testCase.verifyError(@() frames.rotateWorldToBody(q, [1; Inf; 3]), "frames:nonfinite");
        end

        % ---- quatDerivative --------------------------------------------------------------
        function derivativeMatchesAnalyticConstantRateRotation(testCase)
            % q(t) = [cos(r t/2); a sin(r t/2)], omega = r a  =>  dq/dt = r/2 [-sin; a cos].
            a = [1; 2; 2] / 3;
            r = 2;
            t = 0.7;
            q = [cos(r*t/2); a * sin(r*t/2)];
            expected = r / 2 * [-sin(r*t/2); a * cos(r*t/2)];
            testCase.verifyEqual(frames.quatDerivative(q, r * a), expected, "AbsTol", testCase.Deriv);
        end

        function derivativeUsesBodyRateOnTheRight(testCase)
            % q0 = +90 deg about x, body rate r about z. q0 (x) [0 0 0 r] = r [0 0 -s c] (hand-computed);
            % a world-rate (left) product would give +s: this test tells them apart.
            c = testCase.C;
            r = 3;
            testCase.verifyEqual(frames.quatDerivative([c; c; 0; 0], [0; 0; r]), ...
                r / 2 * [0; 0; -c; c], "AbsTol", testCase.Tight);
        end

        function derivativeDoesNotNormalise(testCase)
            % Documented contract: 2*q gives 2*dq (a normalising implementation would not).
            c = testCase.C;
            r = 3;
            testCase.verifyEqual(frames.quatDerivative(2 * [c; c; 0; 0], [0; 0; r]), ...
                r * [0; 0; -c; c], "AbsTol", testCase.Tight);
        end

        function derivativeRejectsBadRate(testCase)
            q = [1; 0; 0; 0];
            testCase.verifyError(@() frames.quatDerivative(q, [1; 2]), "frames:size");
            testCase.verifyError(@() frames.quatDerivative(q, [1 2 3]), "frames:size");   % row vector
            testCase.verifyError(@() frames.quatDerivative(q, [NaN; 0; 0]), "frames:nonfinite");
            testCase.verifyError(@() frames.quatDerivative(q, single([0; 0; 1])), "frames:type");
        end

        % ---- quatAlignSign ---------------------------------------------------------------
        function alignSignPicksTheCloserSign(testCase)
            ref = [1; 0; 0; 0];
            testCase.verifyEqual(frames.quatAlignSign([-0.6; 0.8; 0; 0], ref), [0.6; -0.8; 0; 0]);
            testCase.verifyEqual(frames.quatAlignSign([0.6; 0.8; 0; 0], ref), [0.6; 0.8; 0; 0]);
            % exactly orthogonal: ||q - ref|| = ||q + ref||, keep q
            testCase.verifyEqual(frames.quatAlignSign([0; 1; 0; 0], ref), [0; 1; 0; 0]);
        end

        function alignSignEachComponentCanDecideTheSign(testCase)
            % Only component k is nonzero and opposite to the reference: the sign must flip.
            for k = 1:4
                e = zeros(4, 1);
                e(k) = 1;
                testCase.verifyEqual(frames.quatAlignSign(e, -e), -e, sprintf("component %d", k));
            end
        end

        function alignSignAgainstOneReference(testCase)
            % Second column is closer to -ref: the whole column flips, not only one row.
            q = [1 1 1; 0 0 0; 0 0 0; 1 -1 0.5] ./ [sqrt(2) sqrt(2) sqrt(1.25)];
            aligned = frames.quatAlignSign(q, [0; 0; 0; 1]);
            testCase.verifyEqual(aligned, q .* [1 -1 1]);
        end

        function alignSignColumnByColumn(testCase)
            % Different reference per column, hand-computed: keep, flip, orthogonal -> keep.
            q = [0.5 0.5 0; 0.5 0.5 1; 0.5 0.5 0; 0.5 0.5 0];
            ref = [1 0 1; 0 -1 0; 0 -1 0; 0 -1 0];
            expected = [0.5 -0.5 0; 0.5 -0.5 1; 0.5 -0.5 0; 0.5 -0.5 0];
            testCase.verifyEqual(frames.quatAlignSign(q, ref), expected);
        end

        function alignSignRejectsBadInput(testCase)
            testCase.verifyError(@() frames.quatAlignSign(ones(3, 2), [1; 0; 0; 0]), "frames:size");
            testCase.verifyError(@() frames.quatAlignSign(ones(4, 2), ones(4, 3)), "frames:size");
            testCase.verifyError(@() frames.quatAlignSign(ones(4, 2, 2), [1; 0; 0; 0]), "frames:size");
            testCase.verifyError(@() frames.quatAlignSign(ones(4, 2), ones(4, 1, 2)), "frames:size");
            testCase.verifyError(@() frames.quatAlignSign(single(ones(4, 2)), [1; 0; 0; 0]), "frames:type");
            testCase.verifyError(@() frames.quatAlignSign([1; 0; 0; NaN], [1; 0; 0; 0]), "frames:nonfinite");
            testCase.verifyError(@() frames.quatAlignSign([1; 0; 0; 0], [NaN; 0; 0; 0]), "frames:nonfinite");
            % one bad column among good ones must still be caught (the check is over all elements)
            testCase.verifyError(@() frames.quatAlignSign([1 1; 0 0; 0 0; 0 NaN], [1; 0; 0; 0]), "frames:nonfinite");
            testCase.verifyError(@() frames.quatAlignSign([1 1; 0 0; 0 0; 0 0], [1 1; 0 Inf; 0 0; 0 0]), "frames:nonfinite");
            testCase.verifyError(@() frames.quatAlignSign(ones(4, 2), ones(3, 1)), "frames:size");
            testCase.verifyError(@() frames.quatAlignSign(ones(4, 2), single([1; 0; 0; 0])), "frames:type");
            testCase.verifyError(@() frames.quatAlignSign([1; 0; 0; 1i], [1; 0; 0; 0]), "frames:type");
        end
    end
end
