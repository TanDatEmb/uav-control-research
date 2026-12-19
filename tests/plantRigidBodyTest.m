classdef plantRigidBodyTest < matlab.unittest.TestCase
    % plant: 6-DOF rigid body, Quad X static thrust/torque, fixed-step RK4 (issue #16).
    % State x (13x1), same order as the state of the groundtruth topics: [pos_ned_m(3); vel_ned_m_s(3); q_wb(4); rates_rad_s(3)].
    % Inputs are a body-frame (FRD) force [N] and torque [N m], held constant over a step.
    % Expected values are hand-computed or analytic; none is produced by the code under test.
    %
    % Quaternion normalisation: plant.rk4Step normalises q ONCE after each full RK4 step (not per stage).
    % plant.rigidBodyDerivative never normalises.
    %
    % Tolerances (error analysis; eps = 2.2e-16, n = number of steps):
    %   Accum  = 4 n eps  rounding accumulated by n steps on a unit-size quantity (each step adds <= ~eps).
    %   Tight  = 8 eps    a handful of flops on unit-size values.
    %   The acceptance targets of ROADMAP M1 (1e-6 relative free-fall, 1e-6 m hover drift, 1e-9 |q|-1,
    %   1e-6 relative |L|) are checked as stated; the tighter bounds below them show the margin.

    properties (Constant)
        Dt = 0.25e-3;          % s, plant base step (ADR-0001 D6)
        G = 9.80665;           % m/s^2, standard gravity
        Tight = 8 * eps;
    end

    methods (TestClassSetup)
        function putVehicleConfigOnPath(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, "src")));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, "config", "vehicle")));
        end
    end

    methods (Static)
        function p = params()
            entries = rigid_body_params();
            p = entries.rigid_body_params;
        end

        function x = state(q, w)
            % At the origin, at rest, attitude q, body rates w.
            if nargin < 1, q = [1; 0; 0; 0]; end
            if nargin < 2, w = [0; 0; 0]; end
            x = [zeros(6, 1); q; w];
        end

        function X = simulate(x0, force, torque, n, p)
            X = zeros(13, n + 1);
            X(:, 1) = x0;
            for k = 1:n
                X(:, k + 1) = plant.rk4Step(X(:, k), force, torque, plantRigidBodyTest.Dt, p);
            end
        end

        function tol = accum(n)
            tol = 4 * n * eps;
        end
    end

    properties (TestParameter)
        % Hover (thrust m*g along body -z) must hold at any heading.
        Heading = struct("identity", [1; 0; 0; 0], "yaw90", [sqrt(0.5); 0; 0; sqrt(0.5)], ...
            "yaw37", [cos(37 * pi / 360); 0; 0; sin(37 * pi / 360)]);
    end

    methods (Test)
        % ---- config/vehicle/rigid_body_params ---------------------------------------------
        function configDescribesAQuadXWithPhysicalValues(testCase)
            p = plantRigidBodyTest.params();
            testCase.verifyGreaterThan(p.mass_kg, 0);
            testCase.verifyEqual(p.inertia_kg_m2, p.inertia_kg_m2');
            testCase.verifyGreaterThan(min(eig(p.inertia_kg_m2)), 0);
            testCase.verifyEqual(p.gravity_m_s2, testCase.G);
            testCase.verifySize(p.motor_pos_frd_m, [3 4]);
            arm = norm(p.motor_pos_frd_m(:, 1));
            testCase.verifyGreaterThan(arm, 0);
            testCase.verifyEqual(vecnorm(p.motor_pos_frd_m), arm * ones(1, 4), "AbsTol", testCase.Tight * arm);   % equal arms
            % Quad X, PX4 order: 1 front-right, 2 rear-left, 3 front-left, 4 rear-right (FRD: x forward, y right).
            testCase.verifyEqual(sign(p.motor_pos_frd_m), [1 -1 1 -1; 1 -1 -1 1; -1 -1 -1 -1]);   % z: rotors sit above the body origin (FRD z up is negative)
            testCase.verifyEqual(abs(p.motor_pos_frd_m(1, :)), abs(p.motor_pos_frd_m(2, :)), ...
                "AbsTol", testCase.Tight * arm);   % 45 deg arms: an X, not an H
            testCase.verifyEqual(p.motor_spin_dir, [1 1 -1 -1]);   % +1 = counter-clockwise seen from above
            testCase.verifyGreaterThan(p.yaw_torque_per_thrust_m, 0);
        end

        % ---- rigidBodyDerivative ----------------------------------------------------------
        function derivativeOfFreeBodyIsGravityOnly(testCase)
            p = plantRigidBodyTest.params();
            x = [1; 2; 3; 4; 5; 6; 0.5; 0.5; -0.5; 0.5; 0; 0; 0];
            dx = plant.rigidBodyDerivative(x, zeros(3, 1), zeros(3, 1), p);
            testCase.verifyEqual(dx(1:3), [4; 5; 6]);                       % d(pos) = vel
            testCase.verifyEqual(dx(4:6), [0; 0; testCase.G]);              % NED: gravity is +z
            testCase.verifyEqual(dx(7:13), zeros(7, 1));
        end

        function derivativeRotatesBodyForceToWorld(testCase)
            % Roll theta about x, thrust T = m g / cos(theta) along body -z:
            % R*[0;0;-T] = [0; sin(theta) T; -cos(theta) T], so world acceleration = [0; g tan(theta); 0].
            p = plantRigidBodyTest.params();
            theta = pi / 6;
            q = [cos(theta / 2); sin(theta / 2); 0; 0];
            T = p.mass_kg * testCase.G / cos(theta);
            dx = plant.rigidBodyDerivative(plantRigidBodyTest.state(q), [0; 0; -T], zeros(3, 1), p);
            testCase.verifyEqual(dx(4:6), [0; testCase.G * tan(theta); 0], ...
                "AbsTol", 16 * eps * testCase.G / cos(theta));
        end

        function derivativeUsesBodyRatesForTheQuaternion(testCase)
            % q0 = +90 deg about x, body rate r about z: dq = r/2 [0; 0; -c; c] (hand-computed, body rate on the right).
            c = sqrt(0.5);
            r = 3;
            dx = plant.rigidBodyDerivative(plantRigidBodyTest.state([c; c; 0; 0], [0; 0; r]), ...
                zeros(3, 1), zeros(3, 1), plantRigidBodyTest.params());
            testCase.verifyEqual(dx(7:10), r / 2 * [0; 0; -c; c], "AbsTol", testCase.Tight * r);
        end

        function derivativeAngularAccelerationFollowsEulerEquations(testCase)
            % I = diag(0.01, 0.02, 0.04), w = [1; 2; 3], tau = [0.1; 0.2; 0.3]:
            % I dw = tau - w x (I w);  I w = [0.01; 0.04; 0.12];  w x (I w) = [2*0.12-3*0.04; 3*0.01-1*0.12; 1*0.04-2*0.01]
            %                                                              = [0.12; -0.09; 0.02]
            % dw = [(0.1-0.12)/0.01; (0.2+0.09)/0.02; (0.3-0.02)/0.04] = [-2; 14.5; 7]
            p = plantRigidBodyTest.params();
            p.inertia_kg_m2 = diag([0.01 0.02 0.04]);
            dx = plant.rigidBodyDerivative(plantRigidBodyTest.state([1; 0; 0; 0], [1; 2; 3]), ...
                zeros(3, 1), [0.1; 0.2; 0.3], p);
            testCase.verifyEqual(dx(11:13), [-2; 14.5; 7], "AbsTol", 64 * eps);
        end

        function derivativeUsesTheFullInertiaMatrix(testCase)
            % Off-diagonal inertia: dw = I \ tau at w = 0. I = [2 1; 1 2] in the x-y block, tau = [3; 0; 0]:
            % dw = [2; -1; 0] (inverse of [2 1; 1 2] is [2 -1; -1 2]/3, times [3; 0]).
            p = plantRigidBodyTest.params();
            p.inertia_kg_m2 = [2 1 0; 1 2 0; 0 0 1];
            dx = plant.rigidBodyDerivative(plantRigidBodyTest.state(), zeros(3, 1), [3; 0; 0], p);
            testCase.verifyEqual(dx(11:13), [2; -1; 0], "AbsTol", testCase.Tight * 2);
        end

        function derivativeDoesNotNormaliseTheQuaternion(testCase)
            % Documented contract: 2*q gives 2*dq (a normalising derivative would not).
            c = sqrt(0.5);
            r = 3;
            dx = plant.rigidBodyDerivative(plantRigidBodyTest.state(2 * [c; c; 0; 0], [0; 0; r]), ...
                zeros(3, 1), zeros(3, 1), plantRigidBodyTest.params());
            testCase.verifyEqual(dx(7:10), r * [0; 0; -c; c], "AbsTol", testCase.Tight * r);
        end

        function responseFollowsMassAndInertiaFromTheConfig(testCase)
            % Same force and torque, doubled mass / inertia: half the acceleration, no code change.
            p = plantRigidBodyTest.params();
            force = [0; 0; -p.mass_kg * testCase.G];
            torque = [0.4; 0; 0];
            base = plant.rigidBodyDerivative(plantRigidBodyTest.state(), force, torque, p);
            testCase.verifyEqual(base(4:6), zeros(3, 1), "AbsTol", 4 * eps * testCase.G);   % hover thrust
            p.mass_kg = 2 * p.mass_kg;
            heavier = plant.rigidBodyDerivative(plantRigidBodyTest.state(), force, torque, p);
            testCase.verifyEqual(heavier(4:6), [0; 0; testCase.G / 2], "AbsTol", testCase.Tight * testCase.G);
            p = plantRigidBodyTest.params();
            p.inertia_kg_m2 = 2 * p.inertia_kg_m2;
            stiffer = plant.rigidBodyDerivative(plantRigidBodyTest.state(), force, torque, p);
            testCase.verifyEqual(stiffer(11:13), base(11:13) / 2, "AbsTol", testCase.Tight * norm(base(11:13)));
        end

        function derivativeRejectsBadInput(testCase)
            p = plantRigidBodyTest.params();
            x = plantRigidBodyTest.state();
            z = zeros(3, 1);
            testCase.verifyError(@() plant.rigidBodyDerivative(x(1:12), z, z, p), "plant:size");
            testCase.verifyError(@() plant.rigidBodyDerivative(x, [0 0 0], z, p), "plant:size");
            testCase.verifyError(@() plant.rigidBodyDerivative(x, z, [0; 0], p), "plant:size");
            bad = x;
            bad(5) = NaN;
            testCase.verifyError(@() plant.rigidBodyDerivative(bad, z, z, p), "plant:nonfinite");
            testCase.verifyError(@() plant.rigidBodyDerivative(x, [0; Inf; 0], z, p), "plant:nonfinite");
            testCase.verifyError(@() plant.rigidBodyDerivative(single(x), z, z, p), "plant:type");
        end

        function derivativeRejectsBadParameters(testCase)
            p = plantRigidBodyTest.params();
            x = plantRigidBodyTest.state();
            z = zeros(3, 1);
            call = @(q) plant.rigidBodyDerivative(x, z, z, q);
            testCase.verifyError(@() call(rmfield(p, "mass_kg")), "plant:params");
            testCase.verifyError(@() call(rmfield(p, "inertia_kg_m2")), "plant:params");
            testCase.verifyError(@() call(rmfield(p, "gravity_m_s2")), "plant:params");
            q = p; q.mass_kg = 0;
            testCase.verifyError(@() call(q), "plant:params");
            q = p; q.mass_kg = NaN;
            testCase.verifyError(@() call(q), "plant:params");
            q = p; q.inertia_kg_m2 = [1 0.1 0; 0 1 0; 0 0 1];                % not symmetric
            testCase.verifyError(@() call(q), "plant:params");
            q = p; q.inertia_kg_m2 = diag([1 1 -1]);                          % not positive definite
            testCase.verifyError(@() call(q), "plant:params");
            q = p; q.inertia_kg_m2 = eye(2);
            testCase.verifyError(@() call(q), "plant:params");
        end

        % ---- rk4Step -----------------------------------------------------------------------
        function stepRejectsBadTimeStep(testCase)
            p = plantRigidBodyTest.params();
            x = plantRigidBodyTest.state();
            z = zeros(3, 1);
            for dt = {0, -1e-3, NaN, Inf, [1e-3 1e-3]}
                testCase.verifyError(@() plant.rk4Step(x, z, z, dt{1}, p), "plant:dt");
            end
        end

        function stepKeepsTheQuaternionUnitLength(testCase)
            p = plantRigidBodyTest.params();
            x = plantRigidBodyTest.state([0.6; 0.0; 0.8; 0], [2; -1; 3]);
            for k = 1:100
                x = plant.rk4Step(x, zeros(3, 1), zeros(3, 1), 0.01, p);
                testCase.verifyEqual(norm(x(7:10)), 1, "AbsTol", testCase.Tight);
            end
        end

        function stepMatchesTheAnalyticConstantRateRotation(testCase)
            % Spherical inertia, no torque: rates stay constant, q(t) = q0 (x) [cos(|w| t/2); w/|w| sin(|w| t/2)].
            % One step of 0.25 ms: RK4 local error < (|w| h / 2)^5 / 120 ~ 1e-21, so rounding dominates.
            p = plantRigidBodyTest.params();
            p.inertia_kg_m2 = 0.02 * eye(3);
            q0 = [0.5; 0.5; -0.5; 0.5];
            w = [1; 2; 2];                                   % |w| = 3 rad/s
            h = testCase.Dt;
            half = norm(w) * h / 2;
            dq = [cos(half); w / norm(w) * sin(half)];
            expected = frames.quatMultiply(q0, dq);
            x = plant.rk4Step(plantRigidBodyTest.state(q0, w), zeros(3, 1), zeros(3, 1), h, p);
            testCase.verifyEqual(x(7:10), expected, "AbsTol", testCase.Tight);
            testCase.verifyEqual(x(11:13), w, "AbsTol", testCase.Tight * 3);
        end

        function stepNormalisesOnceAfterTheFullStep(testCase)
            % Reference RK4 built from the public (non-normalising) derivative, normalised once at the end.
            % A large step (dt = 0.5 s, 2 rad/s) makes per-stage normalisation differ by ~2e-4, far above rounding.
            p = plantRigidBodyTest.params();
            p.inertia_kg_m2 = 0.02 * eye(3);
            x = plantRigidBodyTest.state([1; 0; 0; 0], [0; 0; 2]);
            force = [0; 0; -p.mass_kg * testCase.G];
            torque = [0; 0; 0.01];
            dt = 0.5;
            k1 = plant.rigidBodyDerivative(x, force, torque, p);
            k2 = plant.rigidBodyDerivative(x + dt / 2 * k1, force, torque, p);
            k3 = plant.rigidBodyDerivative(x + dt / 2 * k2, force, torque, p);
            k4 = plant.rigidBodyDerivative(x + dt * k3, force, torque, p);
            expected = x + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4);
            expected(7:10) = frames.quatNormalize(expected(7:10));
            actual = plant.rk4Step(x, force, torque, dt, p);
            testCase.verifyEqual(actual, expected, "AbsTol", 4 * eps * max(1, norm(expected, inf)));
        end

        function rotatingBodyWithConstantThrustFollowsTheAnalyticTrajectory(testCase)
            % Coupled translation and rotation: constant body force [0; 0; -T], constant roll rate Omega
            % (spherical inertia, no torque). The attitude is a rotation about x by Omega t, so the world
            % acceleration is [0; (T/m) sin(Omega t); g - (T/m) cos(Omega t)], and integrating twice gives
            %   y = T/(m Omega) (t - sin(Omega t)/Omega),  z = g t^2/2 + T/(m Omega^2) (cos(Omega t) - 1).
            % Freezing the force direction over a step (a first-order coupling) misses this by ~1e-3 m.
            p = plantRigidBodyTest.params();
            p.inertia_kg_m2 = 0.02 * eye(3);
            Omega = 2;
            T = 1.5 * p.mass_kg * testCase.G;
            n = round(2 / testCase.Dt);
            X = plantRigidBodyTest.simulate(plantRigidBodyTest.state([1; 0; 0; 0], [Omega; 0; 0]), ...
                [0; 0; -T], zeros(3, 1), n, p);
            t = n * testCase.Dt;
            a = T / (p.mass_kg * Omega);
            expectedPos = [0; a * (t - sin(Omega * t) / Omega); ...
                0.5 * testCase.G * t^2 + a / Omega * (cos(Omega * t) - 1)];
            expectedVel = [0; a * (1 - cos(Omega * t)); testCase.G * t - a * sin(Omega * t)];
            tol = plantRigidBodyTest.accum(n) * max(1, norm(expectedPos, inf));
            testCase.verifyEqual(X(1:3, end), expectedPos, "AbsTol", tol);
            testCase.verifyEqual(X(4:6, end), expectedVel, "AbsTol", tol);
        end

        function stepIsFourthOrderAccurate(testCase)
            % Torque-free spin about z at 3 rad/s: q(1 s) = [cos(1.5); 0; 0; sin(1.5)].
            % Global error ~ C h^4: halving h divides it by 16 (window 12..20 allows 25 % for higher-order terms);
            % Euler would give 2, RK2 4.
            p = plantRigidBodyTest.params();
            p.inertia_kg_m2 = 0.02 * eye(3);
            exact = [cos(1.5); 0; 0; sin(1.5)];
            err = zeros(1, 2);
            steps = [50, 100];
            for k = 1:2
                x = plantRigidBodyTest.state([1; 0; 0; 0], [0; 0; 3]);
                for s = 1:steps(k)
                    x = plant.rk4Step(x, zeros(3, 1), zeros(3, 1), 1 / steps(k), p);
                end
                err(k) = norm(x(7:10) - exact);
            end
            testCase.verifyGreaterThan(err(1), 1e-9, "error must be well above rounding to measure the order");
            ratio = err(1) / err(2);
            testCase.verifyGreaterThan(ratio, 12);
            testCase.verifyLessThan(ratio, 20);
        end

        function energyDriftOfTorqueFreeRotationIsFourthOrder(testCase)
            % The spin test above only sees phase error (pure rotation); this one sees amplitude error: for the
            % asymmetric Euler equations the energy w'Iw/2 is conserved, so its drift is the RK4 truncation error
            % ~ C h^4. Halving h gives a ratio of 16 (window 12..20); a third-order scheme gives 8.
            % Measured with this scenario: 16.6 (h = 0.02 / 0.01), drift 1.3e-10 -> 7.6e-12, far above rounding.
            p = plantRigidBodyTest.params();
            p.inertia_kg_m2 = [0.020 0.001 0.000; 0.001 0.030 0.002; 0.000 0.002 0.050];
            I = p.inertia_kg_m2;
            w0 = [2; 1; 0.5];
            E0 = 0.5 * w0' * I * w0;
            T = 2;
            steps = [100, 200];
            drift = zeros(1, 2);
            for k = 1:2
                x = plantRigidBodyTest.state([1; 0; 0; 0], w0);
                for s = 1:steps(k)
                    x = plant.rk4Step(x, zeros(3, 1), zeros(3, 1), T / steps(k), p);
                    drift(k) = max(drift(k), abs(0.5 * x(11:13)' * I * x(11:13) - E0) / E0);
                end
            end
            testCase.verifyGreaterThan(drift(2), 1e-12, "drift must be well above rounding to measure the order");
            ratio = drift(1) / drift(2);
            testCase.verifyGreaterThan(ratio, 12);
            testCase.verifyLessThan(ratio, 20);
        end

        function constantTorqueFromRestGivesUniformAngularAcceleration(testCase)
            % I = diag(0.02, ...), tau_x = 0.01 N m: alpha = 0.5 rad/s^2; after 1 s: w = 0.5 rad/s,
            % angle = alpha t^2 / 2 = 0.25 rad about x, q = [cos(0.125); sin(0.125); 0; 0]. Axis is fixed, so exact.
            p = plantRigidBodyTest.params();
            p.inertia_kg_m2 = diag([0.02 0.03 0.05]);
            n = round(1 / testCase.Dt);
            X = plantRigidBodyTest.simulate(plantRigidBodyTest.state(), zeros(3, 1), [0.01; 0; 0], n, p);
            testCase.verifyEqual(X(11:13, end), [0.5; 0; 0], "AbsTol", plantRigidBodyTest.accum(n));
            testCase.verifyEqual(X(7:10, end), [cos(0.125); sin(0.125); 0; 0], "AbsTol", plantRigidBodyTest.accum(n));
        end

        function stepRejectsBadInputAndParameters(testCase)
            p = plantRigidBodyTest.params();
            x = plantRigidBodyTest.state();
            z = zeros(3, 1);
            dt = 1e-3;
            nanState = x;
            nanState(2) = NaN;
            testCase.verifyError(@() plant.rk4Step(x(1:12), z, z, dt, p), "plant:size");
            testCase.verifyError(@() plant.rk4Step(x, [0 0 0], z, dt, p), "plant:size");
            testCase.verifyError(@() plant.rk4Step(x, z, [0; 0], dt, p), "plant:size");
            testCase.verifyError(@() plant.rk4Step(nanState, z, z, dt, p), "plant:nonfinite");
            testCase.verifyError(@() plant.rk4Step(x, [0; NaN; 0], z, dt, p), "plant:nonfinite");
            testCase.verifyError(@() plant.rk4Step(x, z, [Inf; 0; 0], dt, p), "plant:nonfinite");
            testCase.verifyError(@() plant.rk4Step(single(x), z, z, dt, p), "plant:type");
            testCase.verifyError(@() plant.rk4Step(x + 1i, z, z, dt, p), "plant:type");
            testCase.verifyError(@() plant.rk4Step(x, z, z, single(dt), p), "plant:dt");
            testCase.verifyError(@() plant.rk4Step(x, z, z, dt, rmfield(p, "mass_kg")), "plant:params");
            q = p; q.inertia_kg_m2 = diag([1 1 -1]);
            testCase.verifyError(@() plant.rk4Step(x, z, z, dt, q), "plant:params");
            testCase.verifyError(@() plant.rk4Step(x, z, z, dt, 5), "plant:params");
        end

        function stepRejectsANonUnitQuaternion(testCase)
            % The force rotation assumes |q| = 1; a bad initial state must not run silently
            % (q = [0; 1e-3; 0; 0] would apply a rotation of about +I and push the thrust the wrong way).
            p = plantRigidBodyTest.params();
            z = zeros(3, 1);
            force = [0; 0; -15];
            for q = {[0; 1e-3; 0; 0], zeros(4, 1), 1.001 * [1; 0; 0; 0], 0.999 * [1; 0; 0; 0]}
                testCase.verifyError(@() plant.rk4Step(plantRigidBodyTest.state(q{1}), force, z, 1e-3, p), "plant:quaternion");
            end
            x = plant.rk4Step(plantRigidBodyTest.state((1 + 1e-9) * [1; 0; 0; 0]), force, z, 1e-3, p);   % within 1e-6: accepted
            testCase.verifyEqual(norm(x(7:10)), 1, "AbsTol", testCase.Tight);
        end

        function stepRejectsADivergingState(testCase)
            p = plantRigidBodyTest.params();
            z = zeros(3, 1);
            testCase.verifyError(@() plant.rk4Step(plantRigidBodyTest.state(), z, z, 1e308, p), "plant:nonfinite");
        end

        function sparseAndOtherUnusualClassesAreRejected(testCase)
            p = plantRigidBodyTest.params();
            x = plantRigidBodyTest.state();
            z = zeros(3, 1);
            testCase.verifyError(@() plant.rigidBodyDerivative(sparse(x), z, z, p), "plant:type");
            testCase.verifyError(@() plant.rigidBodyDerivative(int32(x), z, z, p), "plant:type");
            testCase.verifyError(@() plant.rigidBodyDerivative(x > 0, z, z, p), "plant:type");
            testCase.verifyError(@() plant.rigidBodyDerivative([], z, z, p), "plant:size");
            testCase.verifyError(@() plant.rk4Step(x, z, z, sparse(1e-3), p), "plant:dt");
            q = p; q.inertia_kg_m2 = sparse(p.inertia_kg_m2);
            testCase.verifyError(@() plant.rigidBodyDerivative(x, z, z, q), "plant:params");
            q = p; q.mass_kg = sparse(p.mass_kg);
            testCase.verifyError(@() plant.rigidBodyDerivative(x, z, z, q), "plant:params");
            testCase.verifyError(@() plant.rigidBodyDerivative(x, z, z, [p p]), "plant:params");
            testCase.verifyError(@() plant.rigidBodyDerivative(x, z, z, struct([])), "plant:params");
            q = p; q.motor_spin_dir = sparse(p.motor_spin_dir);
            testCase.verifyError(@() plant.quadXWrench(ones(4, 1), q), "plant:params");
            q = p; q.motor_pos_frd_m = sparse(p.motor_pos_frd_m);
            testCase.verifyError(@() plant.quadXWrench(ones(4, 1), q), "plant:params");
            q = p; q.yaw_torque_per_thrust_m = sparse(p.yaw_torque_per_thrust_m);
            testCase.verifyError(@() plant.quadXWrench(ones(4, 1), q), "plant:params");
            testCase.verifyError(@() plant.quadXWrench(sparse(ones(4, 1)), p), "plant:type");
        end

        function veryLargeInertiaIsAccepted(testCase)
            % Regression guard: a valid finite symmetric positive definite matrix near realmax stays accepted.
            % (I + I' overflows to Inf here; MATLAB's chol still accepts Inf entries, so this does not
            % distinguish the symmetrisation variants.)
            p = plantRigidBodyTest.params();
            p.inertia_kg_m2 = [1e308 1e307 0; 1e307 1e308 0; 0 0 1e308];
            dx = plant.rigidBodyDerivative(plantRigidBodyTest.state(), zeros(3, 1), zeros(3, 1), p);
            testCase.verifyEqual(dx(11:13), zeros(3, 1));
        end

        function complexInputsAreRejected(testCase)
            p = plantRigidBodyTest.params();
            x = plantRigidBodyTest.state();
            z = zeros(3, 1);
            testCase.verifyError(@() plant.rigidBodyDerivative(x + 1i, z, z, p), "plant:type");
            testCase.verifyError(@() plant.rigidBodyDerivative(x, z + 1i, z, p), "plant:type");
            testCase.verifyError(@() plant.quadXWrench([1; 1; 1; 1i], p), "plant:type");
        end

        function zeroGravityIsAllowedAndGivesNoAcceleration(testCase)
            p = plantRigidBodyTest.params();
            p.gravity_m_s2 = 0;
            dx = plant.rigidBodyDerivative(plantRigidBodyTest.state(), zeros(3, 1), zeros(3, 1), p);
            testCase.verifyEqual(dx, zeros(13, 1));
            p.gravity_m_s2 = -1;
            testCase.verifyError(@() plant.rigidBodyDerivative(plantRigidBodyTest.state(), zeros(3, 1), zeros(3, 1), p), "plant:params");
        end

        function zeroYawCoefficientGivesNoYawTorque(testCase)
            p = plantRigidBodyTest.params();
            p.yaw_torque_per_thrust_m = 0;
            [~, torque] = plant.quadXWrench([1; 2; 3; 4], p);
            testCase.verifyEqual(torque(3), 0);
            p.yaw_torque_per_thrust_m = -0.01;
            testCase.verifyError(@() plant.quadXWrench([1; 2; 3; 4], p), "plant:params");
        end

        % ---- acceptance criteria of issue #16 / ROADMAP M1 ---------------------------------
        function freeFallMatchesHalfGTSquared(testCase)
            % AC 1: z(t) = g t^2 / 2 within 1e-6 relative over 5 s. RK4 is exact for this polynomial,
            % so the real error is rounding: <= Accum.
            p = plantRigidBodyTest.params();
            n = round(5 / testCase.Dt);
            q0 = [0.5; 0.5; -0.5; 0.5];                      % any attitude: gravity does not depend on it
            X = plantRigidBodyTest.simulate(plantRigidBodyTest.state(q0), zeros(3, 1), zeros(3, 1), n, p);
            t = (0:n) * testCase.Dt;
            expected = 0.5 * testCase.G * t.^2;
            relative = abs(X(3, 2:end) - expected(2:end)) ./ expected(2:end);
            testCase.verifyLessThan(max(relative), 1e-6);                                  % acceptance target
            testCase.verifyLessThan(max(relative), plantRigidBodyTest.accum(n));          % rounding bound
            testCase.verifyEqual(X(6, end), testCase.G * t(end), "RelTol", plantRigidBodyTest.accum(n));
            testCase.verifyEqual(X(1:2, :), zeros(2, n + 1));                              % no sideways motion
            testCase.verifyEqual(X(11:13, :), zeros(3, n + 1));
            testCase.verifyEqual(X(7:10, end), q0, "AbsTol", testCase.Tight);
        end

        function hoverHoldsPositionForTenSeconds(testCase, Heading)
            % AC 2: T = m g along body -z: drift < 1e-6 m over 10 s. Residual acceleration is the rounding of
            % g - (m g)/m <= 2 eps g = 4.4e-15 m/s^2, so drift <= g_res t^2 / 2 = 2.2e-13 m; bound 1e-12.
            p = plantRigidBodyTest.params();
            n = round(10 / testCase.Dt);
            force = [0; 0; -p.mass_kg * testCase.G];
            X = plantRigidBodyTest.simulate(plantRigidBodyTest.state(Heading), force, zeros(3, 1), n, p);
            drift = max(vecnorm(X(1:3, :)));
            testCase.verifyLessThan(drift, 1e-6);                                          % acceptance target
            testCase.verifyLessThan(drift, 1e-12);                                         % error-analysis bound
            testCase.verifyEqual(X(11:13, end), zeros(3, 1));
        end

        function torqueFreeRotationConservesNormAndMomentum(testCase)
            % AC 3: |q| = 1 within 1e-9 and |L| conserved within 1e-6 relative over 10 s.
            % Stronger: the world-frame angular momentum vector R (I w) and the energy are constant too
            % (they fail for a wrong rate convention). RK4 truncation is ~1e-14 here (see the energy-drift order test),
            % rounding n eps = 8.9e-12, so 1e-10 leaves an 11x margin.
            p = plantRigidBodyTest.params();
            p.inertia_kg_m2 = [0.020 0.001 0.000; 0.001 0.030 0.002; 0.000 0.002 0.050];
            q0 = frames.quatNormalize([0.9; 0.1; -0.3; 0.2]);
            w0 = [2; 1; 0.5];
            n = round(10 / testCase.Dt);
            X = plantRigidBodyTest.simulate(plantRigidBodyTest.state(q0, w0), zeros(3, 1), zeros(3, 1), n, p);
            I = p.inertia_kg_m2;
            L0 = frames.quatToDcm(q0) * (I * w0);
            E0 = 0.5 * w0' * I * w0;
            stride = 200;                                                                   % every 50 ms
            worstVector = 0; worstNorm = 0; worstEnergy = 0; worstQ = 0;
            for k = 1:stride:n + 1
                qk = X(7:10, k);
                wk = X(11:13, k);
                worstQ = max(worstQ, abs(norm(qk) - 1));
                worstNorm = max(worstNorm, abs(norm(I * wk) - norm(I * w0)) / norm(I * w0));
                worstVector = max(worstVector, norm(frames.quatToDcm(qk) * (I * wk) - L0) / norm(L0));
                worstEnergy = max(worstEnergy, abs(0.5 * wk' * I * wk - E0) / E0);
            end
            testCase.verifyLessThan(worstQ, 1e-9);                                          % acceptance target
            testCase.verifyLessThan(worstNorm, 1e-6);                                       % acceptance target
            testCase.verifyLessThan(worstVector, 1e-10);
            testCase.verifyLessThan(worstEnergy, 1e-10);
        end

        % ---- quadXWrench -------------------------------------------------------------------
        function quadXWrenchGivesHandComputedForceAndTorque(testCase)
            % a = arm / sqrt(2). Thrust acts along body -z at the motor position r_i, torque = r_i x [0;0;-T_i]
            % = [-y_i T_i; x_i T_i; 0]. A counter-clockwise propeller (spin +1, seen from above) pushes the
            % body clockwise seen from above = +z (z is down): yaw torque = spin_i k T_i.
            p = plantRigidBodyTest.params();
            L = 0.2;
            k = 0.02;
            T = 3;
            a = L / sqrt(2);
            p.motor_pos_frd_m = a * [1 -1 1 -1; 1 -1 -1 1; 0 0 0 0];
            p.motor_spin_dir = [1 1 -1 -1];
            p.yaw_torque_per_thrust_m = k;
            tol = 8 * eps * max(a, k) * T;
            cases = {[T; 0; 0; 0], [-a*T;  a*T;  k*T]    % front-right, CCW: roll left, nose up, yaw right
                     [0; T; 0; 0], [ a*T; -a*T;  k*T]    % rear-left, CCW
                     [0; 0; T; 0], [ a*T;  a*T; -k*T]    % front-left, CW
                     [0; 0; 0; T], [-a*T; -a*T; -k*T]};  % rear-right, CW
            for r = 1:size(cases, 1)
                [force, torque] = plant.quadXWrench(cases{r, 1}, p);
                testCase.verifyEqual(force, [0; 0; -T], "AbsTol", tol, sprintf("motor %d force", r));
                testCase.verifyEqual(torque, cases{r, 2}, "AbsTol", tol, sprintf("motor %d torque", r));
            end
        end

        function quadXWrenchEqualThrustGivesPureLift(testCase)
            p = plantRigidBodyTest.params();
            T = 2.5;
            [force, torque] = plant.quadXWrench(T * ones(4, 1), p);
            testCase.verifyEqual(force, [0; 0; -4 * T], "AbsTol", testCase.Tight * 4 * T);
            testCase.verifyEqual(torque, zeros(3, 1), "AbsTol", testCase.Tight * T * max(vecnorm(p.motor_pos_frd_m)));
        end

        function quadXWrenchIsLinearInThrust(testCase)
            p = plantRigidBodyTest.params();
            t1 = [1; 2; 3; 4];
            t2 = [4; 1; 0; 2];
            [f1, m1] = plant.quadXWrench(t1, p);
            [f2, m2] = plant.quadXWrench(t2, p);
            [f12, m12] = plant.quadXWrench(t1 + t2, p);
            testCase.verifyEqual(f12, f1 + f2, "AbsTol", 64 * eps);
            testCase.verifyEqual(m12, m1 + m2, "AbsTol", 64 * eps);
        end

        function quadXHoverThrustGivesZeroAcceleration(testCase)
            % Wrench of m g / 4 per motor fed into the derivative: nothing accelerates.
            p = plantRigidBodyTest.params();
            [force, torque] = plant.quadXWrench(p.mass_kg * testCase.G / 4 * ones(4, 1), p);
            dx = plant.rigidBodyDerivative(plantRigidBodyTest.state(), force, torque, p);
            testCase.verifyEqual(dx(4:6), zeros(3, 1), "AbsTol", 8 * eps * testCase.G);
            % torque rounding <= 4 eps * (arm * T), divided by the smallest inertia
            torqueScale = max(vecnorm(p.motor_pos_frd_m)) * p.mass_kg * testCase.G / 4;
            testCase.verifyEqual(dx(11:13), zeros(3, 1), ...
                "AbsTol", 4 * eps * torqueScale / min(eig(p.inertia_kg_m2)));
        end

        function quadXWrenchRejectsBadInput(testCase)
            p = plantRigidBodyTest.params();
            testCase.verifyError(@() plant.quadXWrench([1; 1; 1], p), "plant:size");
            testCase.verifyError(@() plant.quadXWrench([1 1 1 1], p), "plant:size");
            testCase.verifyError(@() plant.quadXWrench([1; 1; -1; 1], p), "plant:thrust");
            testCase.verifyError(@() plant.quadXWrench([1; NaN; 1; 1], p), "plant:nonfinite");
            testCase.verifyError(@() plant.quadXWrench(single([1; 1; 1; 1]), p), "plant:type");
            testCase.verifyError(@() plant.quadXWrench(ones(4, 1), rmfield(p, "motor_pos_frd_m")), "plant:params");
            testCase.verifyError(@() plant.quadXWrench(ones(4, 1), rmfield(p, "motor_spin_dir")), "plant:params");
            testCase.verifyError(@() plant.quadXWrench(ones(4, 1), rmfield(p, "yaw_torque_per_thrust_m")), "plant:params");
            q = p; q.motor_spin_dir = [1 1 -1 2];
            testCase.verifyError(@() plant.quadXWrench(ones(4, 1), q), "plant:params");
            q = p; q.motor_pos_frd_m = ones(3, 3);
            testCase.verifyError(@() plant.quadXWrench(ones(4, 1), q), "plant:params");
        end
    end
end
