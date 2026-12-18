classdef plantGroundContactTest < matlab.unittest.TestCase
    % plant.contactWrench, plant.groundRestState and the contact path of plant.rk4Step (issue #18).
    %
    % Model: N feet at body points r_i (FRD). Foot i has world height z_i = z + (R r_i)(3) and world
    % vertical (down) speed v_i = vz + (R (w x r_i))(3). With penetration d_i = z_i - ground_z (NED,
    % down positive) the normal force on the body is
    %     Fn_i = 0                                     if d_i <= 0
    %     Fn_i = max(0, k*d_i + c*s(d_i/d0)*v_i)       if d_i > 0,   s(x) = 3x^2 - 2x^3 (x clamped to [0, 1])
    % pointing up (NED -z). The ramp s keeps the force continuous at touch-down; max(0, .) means the
    % ground never pulls.
    % Friction (optional, friction_coefficient mu >= 0 and friction_regularization_speed_m_s vs): per foot in
    % contact, a horizontal force -mu Fn s, s = vt / sqrt(|vt|^2 + vs^2) (vt = horizontal foot velocity in the
    % world). Smooth regularised Coulomb: no stiction, so a push F below mu W makes the vehicle creep at
    % vs F / sqrt((mu W)^2 - F^2) instead of holding still (tested below, stated in the PR). The smooth form
    % replaces a piecewise-linear one whose kink at |vt| = vs made the rate error converge only to first
    % order (8e-6 rad/s at h vs h/2, against 6e-7 and fourth order now).
    % Contact forces are evaluated at every RK4 stage.
    %
    % Tolerances: hand cases use 8 eps relative (a few flops each). The drop-test penetration bound is the
    % undamped energy bound, 1/2 K d^2 = m g (h + d), derived from the parameters, not tuned.

    properties (Constant)
        Tight = 8 * eps;
        Dt = 0.25e-3;
        % Hand-case contact: one foot at r = [0.2; 0.1; 0.1] m.
        One = struct("contact_pos_frd_m", [0.2; 0.1; 0.1], "stiffness_n_m", 1000, ...
            "damping_n_s_m", 50, "damping_ramp_depth_m", 1e-3, "ground_z_ned_m", 0);
    end

    properties (TestParameter)
        BadContactField = struct( ...
            "zeroStiffness", {{"stiffness_n_m", 0}}, ...
            "negativeStiffness", {{"stiffness_n_m", -1}}, ...
            "negativeDamping", {{"damping_n_s_m", -1}}, ...
            "zeroRamp", {{"damping_ramp_depth_m", 0}}, ...
            "nanGround", {{"ground_z_ned_m", NaN}}, ...
            "textStiffness", {{"stiffness_n_m", "1"}}, ...
            "sparseStiffness", {{"stiffness_n_m", sparse(1000)}}, ...
            "rowFeet", {{"contact_pos_frd_m", [0.2 0.1 0.1]}}, ...
            "noFeet", {{"contact_pos_frd_m", zeros(3, 0)}}, ...
            "nanFoot", {{"contact_pos_frd_m", [0.2; NaN; 0.1]}}, ...
            "negativeRamp", {{"damping_ramp_depth_m", -1e-3}}, ...
            "complexStiffness", {{"stiffness_n_m", 1000 + 1i}}, ...
            "vectorGround", {{"ground_z_ned_m", [0 0]}});
    end

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, "src")));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, "config", "vehicle")));
        end
    end

    methods (Test)
        %% Configuration
        function configHasTheDocumentedFields(testCase)
            c = ground_contact_params().ground_contact_params;

            testCase.verifyEqual(sort(string(fieldnames(c))), sort(["contact_pos_frd_m"; "stiffness_n_m"; ...
                "damping_n_s_m"; "damping_ramp_depth_m"; "ground_z_ned_m"; "friction_coefficient"; ...
                "friction_regularization_speed_m_s"]));
            testCase.verifyGreaterThan(c.friction_coefficient, 0);
            testCase.verifyLessThanOrEqual(c.friction_coefficient, 1.5, "rubber or plastic on a hard floor");
            testCase.verifyGreaterThan(c.friction_regularization_speed_m_s, 0);
            testCase.verifyEqual(size(c.contact_pos_frd_m, 1), 3);
            testCase.verifyTrue(all(c.contact_pos_frd_m(3, :) > 0), "feet are below the centre of mass (FRD z down)");
            testCase.verifyGreaterThan(rank(c.contact_pos_frd_m(1:2, :)), 1, "feet are not collinear");
        end

        function contactStaysWithinTheStabilityBounds(testCase)
            % RK4 is stable for lambda*h below about 2.8; the design keeps it at or below 0.5.
            [c, p] = plantGroundContactTest.vehicle();
            n = size(c.contact_pos_frd_m, 2);
            K = n * c.stiffness_n_m;
            testCase.verifyLessThanOrEqual(K, 4e6 * p.mass_kg);
            testCase.verifyLessThanOrEqual(plantGroundContactTest.fastRate(K, n * c.damping_n_s_m, p.mass_kg) * testCase.Dt, 0.5);
            ry2 = sum(c.contact_pos_frd_m(2, :).^2);
            rx2 = sum(c.contact_pos_frd_m(1, :).^2);
            testCase.verifyLessThanOrEqual(plantGroundContactTest.fastRate(c.stiffness_n_m * ry2, c.damping_n_s_m * ry2, p.inertia_kg_m2(1, 1)) * testCase.Dt, 0.5);
            testCase.verifyLessThanOrEqual(plantGroundContactTest.fastRate(c.stiffness_n_m * rx2, c.damping_n_s_m * rx2, p.inertia_kg_m2(2, 2)) * testCase.Dt, 0.5);
        end

        function frictionRegularisationIsStableAtRest(testCase)
            % At rest the friction acts like a damper c_f = mu W / vs on the whole vehicle: rate = c_f / m must
            % keep rate*h at or below 0.5 (RK4 limit about 2.8). The yaw rate through the feet is checked too.
            [c, p] = plantGroundContactTest.vehicle();
            W = p.mass_kg * p.gravity_m_s2;
            cf = c.friction_coefficient * W / c.friction_regularization_speed_m_s;
            rho2 = sum(c.contact_pos_frd_m(1:2, :).^2, "all") / size(c.contact_pos_frd_m, 2);
            testCase.verifyLessThanOrEqual(cf / p.mass_kg * testCase.Dt, 0.5);
            testCase.verifyLessThanOrEqual(cf * rho2 / p.inertia_kg_m2(3, 3) * testCase.Dt, 0.5);
        end

        function allRestEigenvaluesStayWithinTheStepLimit(testCase)
            % Roll/pitch couple with translation through the friction at the feet (0.10 m below the centre), so
            % the uncoupled bounds above are not enough. Central-difference Jacobian of the full 13-state
            % dynamics at the rest state; every eigenvalue times h must stay <= 0.5. Measured 0.473 (0.514
            % with vs = 7 mm/s, which is why vs is 8 mm/s).
            [c, p] = plantGroundContactTest.vehicle();
            x0 = plant.groundRestState(p, c);
            J = zeros(13);
            d = 1e-7;
            for j = 1:13
                e = zeros(13, 1);
                e(j) = d;
                [Fp, Tp] = plant.contactWrench(x0 + e, c);
                [Fm, Tm] = plant.contactWrench(x0 - e, c);
                J(:, j) = (plant.rigidBodyDerivative(x0 + e, Fp, Tp, p) - plant.rigidBodyDerivative(x0 - e, Fm, Tm, p)) / (2 * d);
            end

            testCase.verifyLessThanOrEqual(max(abs(eig(J))) * testCase.Dt, 0.5);
        end

        function dampingRatioIsAtLeastOneInHeaveRollAndPitch(testCase)
            % zeta >= 1 removes the oscillation of the linear spring-damper about rest (it does not stop the hop
            % on a hard impact, where the no-pull clamp acts: see the drop test).
            [c, p] = plantGroundContactTest.vehicle();
            n = size(c.contact_pos_frd_m, 2);
            ry2 = sum(c.contact_pos_frd_m(2, :).^2);
            rx2 = sum(c.contact_pos_frd_m(1, :).^2);
            zeta = @(k, d, m) d / (2 * sqrt(k * m));
            testCase.verifyGreaterThanOrEqual(p.mass_kg * p.gravity_m_s2 / (n * c.stiffness_n_m), c.damping_ramp_depth_m, ...
                "rest depth is beyond the damping ramp, so the damping at rest is the full c");
            testCase.verifyGreaterThanOrEqual(zeta(n * c.stiffness_n_m, n * c.damping_n_s_m, p.mass_kg), 1);
            testCase.verifyGreaterThanOrEqual(zeta(c.stiffness_n_m * ry2, c.damping_n_s_m * ry2, p.inertia_kg_m2(1, 1)), 1);
            testCase.verifyGreaterThanOrEqual(zeta(c.stiffness_n_m * rx2, c.damping_n_s_m * rx2, p.inertia_kg_m2(2, 2)), 1);
        end

        %% contactWrench, hand-computed (one foot at r = [0.2; 0.1; 0.1], k = 1000, c = 50, d0 = 1e-3)
        function noContactAboveTheGround(testCase)
            x = plantGroundContactTest.stateAtDepth(-1e-3);
            [F, T] = plant.contactWrench(x, testCase.One);

            testCase.verifyEqual(F, zeros(3, 1));
            testCase.verifyEqual(T, zeros(3, 1));
        end

        function exactlyTouchingGivesNoForce(testCase)
            [F, T] = plant.contactWrench(plantGroundContactTest.stateAtDepth(0), testCase.One);

            testCase.verifyEqual(F, zeros(3, 1));
            testCase.verifyEqual(T, zeros(3, 1));
        end

        function springForceAndTorqueAtRest(testCase)
            % d = 2 mm, beyond the ramp, v = 0: Fn = 1000 * 2e-3 = 2 N. F = [0; 0; -2].
            % T = r x F = [0.2; 0.1; 0.1] x [0; 0; -2] = [-0.2; 0.4; 0].
            [F, T] = plant.contactWrench(plantGroundContactTest.stateAtDepth(2e-3), testCase.One);

            testCase.verifyEqual(F, [0; 0; -2], "AbsTol", testCase.Tight * 2);
            testCase.verifyEqual(T, [-0.2; 0.4; 0], "AbsTol", testCase.Tight * 0.4);
        end

        function dampingActsOnDownwardSpeed(testCase)
            % d = 2 mm (ramp = 1), vdown = 0.5: Fn = 2 + 50 * 0.5 = 27 N.
            x = plantGroundContactTest.stateAtDepth(2e-3);
            x(6) = 0.5;
            F = plant.contactWrench(x, testCase.One);

            testCase.verifyEqual(F, [0; 0; -27], "AbsTol", testCase.Tight * 27);
        end

        function dampingRampsInSmoothly(testCase)
            % d = 0.5 mm = d0/2: s(0.5) = 3/4 - 2/8 = 0.5. vdown = 0.5: Fn = 1000*5e-4 + 50*0.5*0.5 = 13 N.
            x = plantGroundContactTest.stateAtDepth(5e-4);
            x(6) = 0.5;
            F = plant.contactWrench(x, testCase.One);

            testCase.verifyEqual(F, [0; 0; -13], "AbsTol", testCase.Tight * 13);
        end

        function forceIsContinuousAtTouchDown(testCase)
            x = plantGroundContactTest.stateAtDepth(1e-12);
            x(6) = 5;   % fast impact
            F = plant.contactWrench(x, testCase.One);

            testCase.verifyLessThan(abs(F(3)), 1e-6, "no jump at d = 0+");
        end

        function groundNeverPulls(testCase)
            % d = 2 mm, moving up at 1 m/s: 2 + 50*(-1) < 0, so the force is 0, not +48 N downward.
            x = plantGroundContactTest.stateAtDepth(2e-3);
            x(6) = -1;
            [F, T] = plant.contactWrench(x, testCase.One);

            testCase.verifyEqual(F, zeros(3, 1));
            testCase.verifyEqual(T, zeros(3, 1));
        end

        function bodyRateAddsFootSpeed(testCase)
            % w = [10; 0; 0]: w x r = [0; -1; 1] so the foot moves down at 1 m/s: Fn = 2 + 50*1 = 52 N.
            % F = [0; 0; -52], T = r x F = [-0.1*52; 0.2*52; 0] = [-5.2; 10.4; 0].
            x = plantGroundContactTest.stateAtDepth(2e-3);
            x(11:13) = [10; 0; 0];
            [F, T] = plant.contactWrench(x, testCase.One);

            testCase.verifyEqual(F, [0; 0; -52], "AbsTol", testCase.Tight * 52);
            testCase.verifyEqual(T, [-5.2; 10.4; 0], "AbsTol", testCase.Tight * 10.4);
        end

        function forceIsExpressedInTheBodyFrame(testCase)
            % Roll +90 deg: body y -> world z down. One foot at r = [0; 0.2; 0] is 0.2 m below the centre.
            % d = 1 mm: Fn = 1 N up in the world = body [0; -1; 0]; r x F = [0; 0.2; 0] x [0; -1; 0] = 0.
            c = testCase.One;
            c.contact_pos_frd_m = [0; 0.2; 0];
            c.stiffness_n_m = 1000;
            x = [0; 0; 1e-3 - 0.2; 0; 0; 0; cos(pi/4); sin(pi/4); 0; 0; 0; 0; 0];
            [F, T] = plant.contactWrench(x, c);

            testCase.verifyEqual(F, [0; -1; 0], "AbsTol", 4 * testCase.Tight);
            testCase.verifyEqual(T, zeros(3, 1), "AbsTol", 4 * testCase.Tight);
        end

        function dampingRampFollowsTheSmoothstepAtAQuarter(testCase)
            % d = 0.25 mm = d0/4: s = 3/16 - 2/64 = 0.15625 (a linear ramp would give 0.25).
            % vdown = 0.5: Fn = 1000 * 2.5e-4 + 50 * 0.15625 * 0.5 = 4.15625 N.
            x = plantGroundContactTest.stateAtDepth(2.5e-4);
            x(6) = 0.5;
            F = plant.contactWrench(x, testCase.One);

            testCase.verifyEqual(F, [0; 0; -4.15625], "AbsTol", testCase.Tight * 4.2);
        end

        function rotatingAndTiltedBodyUsesTheWorldVerticalOfTheFootSpeed(testCase)
            % Roll +90 deg: R = [1 0 0; 0 0 -1; 0 1 0]. Foot r = [0.2; 0.2; 0] is 0.2 m below the centre.
            % w = [0; 0; 10] (body z): w x r = [-2; 2; 0], world [-2; 0; 2], so vdown = 2 m/s although the
            % body z component is 0. d = 2 mm: Fn = 2 + 50 * 2 = 102 N, up in the body = [0; -1; 0].
            % F = [0; -102; 0]; T = r x F = [0; 0; 0.2 * (-102)] = [0; 0; -20.4].
            c = testCase.One;
            c.contact_pos_frd_m = [0.2; 0.2; 0];
            x = [0; 0; 2e-3 - 0.2; 0; 0; 0; cos(pi/4); sin(pi/4); 0; 0; 0; 0; 10];
            [F, T] = plant.contactWrench(x, c);

            testCase.verifyEqual(F, [0; -102; 0], "AbsTol", 8 * testCase.Tight * 102);
            testCase.verifyEqual(T, [0; 0; -20.4], "AbsTol", 8 * testCase.Tight * 20.4);
        end

        function onlyTheFootInContactCarriesLoadWhenTilted(testCase)
            % Two feet at r = [0; +-0.2; 0.1], roll a = 0.1 rad. Foot 1 is 2 mm deep, foot 2 is 0.4 sin(a) higher
            % and clear of the ground. Up in the body = [0; -sin a; -cos a]; Fn = 1000 * 2e-3 = 2 N.
            % r1 = [0; 0.2; 0.1], F = 2 [0; -sin a; -cos a]: T_x = 0.2 * (-2 cos a) - 0.1 * (-2 sin a) = -0.4 cos a + 0.2 sin a.
            a = 0.1;
            c = testCase.One;
            c.contact_pos_frd_m = [0 0; 0.2 -0.2; 0.1 0.1];
            z = 2e-3 - (0.2 * sin(a) + 0.1 * cos(a));
            x = [0; 0; z; 0; 0; 0; cos(a / 2); sin(a / 2); 0; 0; 0; 0; 0];
            [F, T] = plant.contactWrench(x, c);

            testCase.verifyEqual(F, 2 * [0; -sin(a); -cos(a)], "AbsTol", 1e-13);
            testCase.verifyEqual(T, [-0.4 * cos(a) + 0.2 * sin(a); 0; 0], "AbsTol", 1e-13);
        end

        function groundHeightShiftsTheContact(testCase)
            c = testCase.One;
            c.ground_z_ned_m = -5;   % ground 5 m above the NED origin
            x = plantGroundContactTest.stateAtDepth(2e-3);
            x(3) = x(3) - 5;
            F = plant.contactWrench(x, c);

            % Position rounding (z is about 5 m) times the stiffness 1000 N/m sets the floor.
            testCase.verifyEqual(F, [0; 0; -2], "AbsTol", testCase.Tight * 5 * 1000);
        end

        function severalFeetAdd(testCase)
            % Two feet at +-0.2 in y, same depth d = 2 mm, k = 1000: F = -4 N, torques cancel in roll.
            c = testCase.One;
            c.contact_pos_frd_m = [0 0; 0.2 -0.2; 0.1 0.1];
            x = plantGroundContactTest.stateAtDepth(2e-3);
            x(3) = 2e-3 - 0.1;
            [F, T] = plant.contactWrench(x, c);

            testCase.verifyEqual(F, [0; 0; -4], "AbsTol", testCase.Tight * 4);
            testCase.verifyEqual(T, zeros(3, 1), "AbsTol", testCase.Tight * 2);
        end

        function invalidContactErrors(testCase, BadContactField)
            c = testCase.One;
            c.(BadContactField{1}) = BadContactField{2};

            testCase.verifyError(@() plant.contactWrench(plantGroundContactTest.stateAtDepth(1e-3), c), "plant:contact");
        end

        function invalidFrictionErrors(testCase)
            c = testCase.One;
            c.friction_coefficient = 0.5;
            c.friction_regularization_speed_m_s = 0.01;
            x = plantGroundContactTest.stateAtDepth(1e-3);
            bad = {{"friction_coefficient", -0.1}, {"friction_coefficient", NaN}, ...
                {"friction_regularization_speed_m_s", 0}, {"friction_regularization_speed_m_s", -1}, ...
                {"friction_regularization_speed_m_s", [0.01 0.01]}};
            for k = 1:numel(bad)
                b = c;
                b.(bad{k}{1}) = bad{k}{2};
                testCase.verifyError(@() plant.contactWrench(x, b), "plant:contact", bad{k}{1});
            end
            onlyMu = rmfield(c, "friction_regularization_speed_m_s");
            onlySpeed = rmfield(c, "friction_coefficient");
            testCase.verifyError(@() plant.contactWrench(x, onlyMu), "plant:contact");
            testCase.verifyError(@() plant.contactWrench(x, onlySpeed), "plant:contact");
        end

        %% Friction, hand-computed (mu = 0.5, vs = 0.01; Fn = 2 N at d = 2 mm, foot r = [0.2; 0.1; 0.1])
        function frictionOpposesSlidingAtHighSpeed(testCase)
            % vel = [0.5; 0; 0]: s = 0.5 / sqrt(0.25 + vs^2) = 0.99980; F = [-0.5 * 2 * s; 0; -2].
            % T = r x F = [-0.2; 0.4 - 0.1 fx; 0.1 fx] with fx = 0.5 * 2 * s.
            x = plantGroundContactTest.stateAtDepth(2e-3);
            x(4) = 0.5;
            s = 0.5 / sqrt(0.5^2 + 0.01^2);
            [F, T] = plant.contactWrench(x, plantGroundContactTest.withFriction(testCase.One));

            testCase.verifyEqual(F, [-s; 0; -2], "AbsTol", 4 * testCase.Tight);
            testCase.verifyEqual(T, [-0.2; 0.4 - 0.1 * s; 0.1 * s], "AbsTol", 4 * testCase.Tight);
        end

        function frictionSaturatesSmoothlyAroundTheRegularisationSpeed(testCase)
            % vs = 0.01. vel = 0.0075: sqrt(0.0075^2 + 0.01^2) = 0.0125, s = 0.6, F_h = -0.5 * 2 * 0.6 = -0.6.
            % vel = vs: s = 1/sqrt(2). vel = 0.02: s = 2/sqrt(5). (a piecewise-linear law would give 0.75, 1, 1.)
            c = plantGroundContactTest.withFriction(testCase.One);
            x = plantGroundContactTest.stateAtDepth(2e-3);
            speeds = [0.0075, 0.01, 0.02];
            expected = [0.6, 1 / sqrt(2), 2 / sqrt(5)];
            for k = 1:3
                x(4) = speeds(k);
                F = plant.contactWrench(x, c);

                testCase.verifyEqual(F, [-expected(k); 0; -2], "AbsTol", 4 * testCase.Tight, sprintf("speed %g", speeds(k)));
            end
        end

        function frictionActsAgainstTheDirectionOfSliding(testCase)
            % vel = [0.0045; 0.006] (speed 0.0075, s = 0.6 along [0.6; 0.8]): F_h = -[0.36; 0.48].
            % A per-axis law would give [-0.0045; -0.006] / sqrt(...) different values. vel = [0; -0.0075] gives
            % F_h = [0; +0.6].
            c = plantGroundContactTest.withFriction(testCase.One);
            x = plantGroundContactTest.stateAtDepth(2e-3);
            x(4:5) = [0.0045; 0.006];
            F = plant.contactWrench(x, c);
            x(4:5) = [0; -0.0075];
            G = plant.contactWrench(x, c);

            testCase.verifyEqual(F, [-0.36; -0.48; -2], "AbsTol", 4 * testCase.Tight);
            testCase.verifyEqual(G, [0; 0.6; -2], "AbsTol", 4 * testCase.Tight);
        end

        function spinningFeetSlideEvenWhenTheCentreIsStill(testCase)
            % w = [0; 0; 10]: w x r = [-1; 2; 0], speed sqrt(5); s = [-1; 2] / sqrt(5 + vs^2).
            % F_h = -0.5 * 2 * s; the vertical foot speed is 0, so Fn stays 2 N.
            x = plantGroundContactTest.stateAtDepth(2e-3);
            x(13) = 10;
            F = plant.contactWrench(x, plantGroundContactTest.withFriction(testCase.One));

            testCase.verifyEqual(F, [1; -2; 0] / sqrt(5 + 0.01^2) + [0; 0; -2], "AbsTol", 4 * testCase.Tight);
        end

        function frictionIsExpressedInTheBodyFrame(testCase)
            % Roll +90 deg (R = [1 0 0; 0 0 -1; 0 1 0]), foot r = [0; 0.2; 0], d = 1 mm = d0: Fn = 1 N.
            % World vel = [0.0075; 0; 0] (north), s = 0.6 -> F_world = [-0.3; 0; -1]; body = R' F = [-0.3; -1; 0].
            % T = r x F = [0; 0.2; 0] x [-0.3; -1; 0] = [0; 0; 0.06].
            c = plantGroundContactTest.withFriction(testCase.One);
            c.contact_pos_frd_m = [0; 0.2; 0];
            x = [0; 0; 1e-3 - 0.2; 0.0075; 0; 0; cos(pi/4); sin(pi/4); 0; 0; 0; 0; 0];
            [F, T] = plant.contactWrench(x, c);

            testCase.verifyEqual(F, [-0.3; -1; 0], "AbsTol", 8 * testCase.Tight);
            testCase.verifyEqual(T, [0; 0; 0.06], "AbsTol", 8 * testCase.Tight);
        end

        function frictionAcrossTheRollAxisIsRotatedIntoTheBodyFrame(testCase)
            % Same roll +90 deg, but the world velocity is east [0; 0.0075; 0], across the roll axis: s = 0.6,
            % F_world = [0; -0.3; -1]; body = R' F = [1 0 0; 0 0 1; 0 -1 0] F = [0; -1; 0.3].
            % T = r x F = [0; 0.2; 0] x [0; -1; 0.3] = [0.06; 0; 0]. Friction left in the world frame would give
            % [0; -0.3; -1] + ... and fail.
            c = plantGroundContactTest.withFriction(testCase.One);
            c.contact_pos_frd_m = [0; 0.2; 0];
            x = [0; 0; 1e-3 - 0.2; 0; 0.0075; 0; cos(pi/4); sin(pi/4); 0; 0; 0; 0; 0];
            [F, T] = plant.contactWrench(x, c);

            testCase.verifyEqual(F, [0; -1; 0.3], "AbsTol", 8 * testCase.Tight);
            testCase.verifyEqual(T, [0.06; 0; 0], "AbsTol", 8 * testCase.Tight);
        end

        function noFrictionWithoutNormalForce(testCase)
            c = plantGroundContactTest.withFriction(testCase.One);
            above = plantGroundContactTest.stateAtDepth(-1e-3);
            above(4) = 1;
            separating = plantGroundContactTest.stateAtDepth(2e-3);
            separating(4:6) = [1; 0; -1];   % Fn = 2 - 50 < 0, clamped to 0

            testCase.verifyEqual(plant.contactWrench(above, c), zeros(3, 1));
            testCase.verifyEqual(plant.contactWrench(separating, c), zeros(3, 1));
        end

        function frictionIsOffWhenTheFieldsAreOmitted(testCase)
            % The hand cases above without friction fields: horizontal force 0 although the foot slides.
            x = plantGroundContactTest.stateAtDepth(2e-3);
            x(4) = 0.5;
            F = plant.contactWrench(x, testCase.One);

            testCase.verifyEqual(F, [0; 0; -2], "AbsTol", 4 * testCase.Tight);
        end

        function invalidStateErrors(testCase)
            testCase.verifyError(@() plant.contactWrench(zeros(12, 1), testCase.One), "plant:size");
            testCase.verifyError(@() plant.contactWrench([zeros(6, 1); 2; 0; 0; 0; zeros(3, 1)], testCase.One), "plant:quaternion");
            testCase.verifyError(@() plant.contactWrench(plantGroundContactTest.stateAtDepth(1e-3), 1), "plant:contact");
        end

        %% Rest and stepping
        function restStateHoldsTheWeight(testCase)
            [c, p] = plantGroundContactTest.vehicle();
            x = plant.groundRestState(p, c);
            [F, T] = plant.contactWrench(x, c);

            testCase.verifyEqual(size(x), [13, 1]);
            testCase.verifyEqual(x(4:6), zeros(3, 1));
            testCase.verifyEqual(x(7:10), [1; 0; 0; 0]);
            testCase.verifyEqual(x(11:13), zeros(3, 1));
            % Same floor as the depth below: force = N k * depth, with depth known to 4 eps(0.1).
            nFeet = size(c.contact_pos_frd_m, 2);
            testCase.verifyEqual(F, [0; 0; -p.mass_kg * p.gravity_m_s2], "AbsTol", 4 * eps * 0.1 * nFeet * c.stiffness_n_m);
            testCase.verifyEqual(T, zeros(3, 1), "AbsTol", 16 * eps * p.mass_kg * p.gravity_m_s2);
            n = size(c.contact_pos_frd_m, 2);
            depth = x(3) + c.contact_pos_frd_m(3, 1) - c.ground_z_ned_m;
            % The depth is a difference of two numbers of size 0.1 m: the floor is 4 eps(0.1), not a relative bound.
            testCase.verifyEqual(depth, p.mass_kg * p.gravity_m_s2 / (n * c.stiffness_n_m), "AbsTol", 4 * eps * 0.1);
        end

        function restStateWorksForOtherFootCounts(testCase)
            % Two feet front and back: depth = m g / (2 k); one foot under the centre: m g / k.
            [c, p] = plantGroundContactTest.vehicle();
            W = p.mass_kg * p.gravity_m_s2;
            for feet = {[0.1 -0.1; 0 0; 0.1 0.1], [0; 0; 0.1]}
                c.contact_pos_frd_m = feet{1};
                n = size(feet{1}, 2);
                x = plant.groundRestState(p, c);
                F = plant.contactWrench(x, c);

                testCase.verifyEqual(x(3) + 0.1, W / (n * c.stiffness_n_m), "AbsTol", 4 * eps * 0.1);
                testCase.verifyEqual(F(3), -W, "AbsTol", 4 * eps * 0.1 * n * c.stiffness_n_m);
            end
        end

        function restStateRejectsUnbalancedFeet(testCase)
            [c, p] = plantGroundContactTest.vehicle();
            tilted = c;
            tilted.contact_pos_frd_m(3, 1) = 0.2;   % one foot lower than the others
            offset = c;
            offset.contact_pos_frd_m(1, :) = offset.contact_pos_frd_m(1, :) + 0.05;   % centroid not under the centre of mass

            testCase.verifyError(@() plant.groundRestState(p, tilted), "plant:contact");
            testCase.verifyError(@() plant.groundRestState(p, offset), "plant:contact");
        end

        function contactIntegrationIsFourthOrderInSmoothContact(testCase)
            % Stay inside the contact (no touch-down, no hop): the error against a 4x finer run falls by 16
            % per halving of h. Measured ratios 16.8 and 16.5 at rest rates, 20.6 and 18.2 with a body rate of
            % 15 rad/s about z (stage quaternions are off unit length by up to 3e-5 at h = 1 ms; order kept).
            % (h = 1 ms, 0.5 ms, 0.25 ms; reference 62.5 us.)
            % A stage that does not use its own state (e.g. k4 from k1) gives a lower order and fails the window.
            [c, p] = plantGroundContactTest.vehicle();
            x0 = plant.groundRestState(p, c);
            x0(3) = x0(3) + 3e-4;                         % 0.3 mm deeper than rest
            x0(7:10) = [cos(0.0005); sin(0.0005); 0; 0];  % small roll
            x0(4:6) = [0.05; 0; 0];
            x0(11:13) = [0.2; 0.02; 15];
            hs = [1e-3, 5e-4, 2.5e-4];
            ref = plantGroundContactTest.simulate(x0, 0.03, hs(3) / 4, p, c);
            err = zeros(1, 3);
            for i = 1:3
                X = plantGroundContactTest.simulate(x0, 0.03, hs(i), p, c);
                err(i) = norm(X(:, end) - ref(:, end));
            end

            testCase.verifyGreaterThan(err(1) / err(2), 12);
            testCase.verifyLessThan(err(1) / err(2), 25);
            testCase.verifyGreaterThan(err(2) / err(3), 12);
            testCase.verifyLessThan(err(2) / err(3), 25);
        end

        function restStateFollowsTheGroundHeight(testCase)
            [c, p] = plantGroundContactTest.vehicle();
            c.ground_z_ned_m = -5;
            x = plant.groundRestState(p, c);
            [F, T] = plant.contactWrench(x, c);

            testCase.verifyEqual(F, [0; 0; -p.mass_kg * p.gravity_m_s2], "AbsTol", 8 * eps * 5 * 4 * c.stiffness_n_m);
            testCase.verifyEqual(T, zeros(3, 1), "AbsTol", 8 * eps * 5 * 4 * c.stiffness_n_m * 0.3);
        end

        function stepRejectsInvalidContact(testCase)
            [c, p] = plantGroundContactTest.vehicle();
            x = plant.groundRestState(p, c);
            z = zeros(3, 1);
            missing = rmfield(c, "damping_n_s_m");
            c.stiffness_n_m = -1;

            testCase.verifyError(@() plant.rk4Step(x, z, z, 0.25e-3, p, c), "plant:contact");
            testCase.verifyError(@() plant.rk4Step(x, z, z, 0.25e-3, p, missing), "plant:contact");
            testCase.verifyError(@() plant.rk4Step(x, z, z, 0.25e-3, p, 3), "plant:contact");
        end

        function slidingFrictionIntegrationIsFourthOrder(testCase)
            % Sliding and spinning on the ground (0.3 m/s north, 0.1 m/s west, 2 rad/s yaw), 50 ms, no touch-down or
            % lift-off: error against a 4x finer run for h = 0.5, 0.25, 0.125 ms falls by 18 and 17 (measured; 16 for
            % fourth order). A piecewise-linear friction law gave first order here, which is why the law is smooth.
            [c, p] = plantGroundContactTest.vehicle();
            x0 = plant.groundRestState(p, c);
            x0(4:5) = [0.3; -0.1];
            x0(13) = 2;
            hs = [0.5e-3, 0.25e-3, 0.125e-3];
            ref = plantGroundContactTest.simulate(x0, 0.05, hs(3) / 4, p, c);
            err = zeros(1, 3);
            for i = 1:3
                X = plantGroundContactTest.simulate(x0, 0.05, hs(i), p, c);
                err(i) = norm(X(:, end) - ref(:, end));
            end

            testCase.verifyGreaterThan(err(1) / err(2), 12);
            testCase.verifyLessThan(err(1) / err(2), 25);
            testCase.verifyGreaterThan(err(2) / err(3), 12);
            testCase.verifyLessThan(err(2) / err(3), 25);
        end

        function stepWithoutContactArgumentIsUnchanged(testCase)
            [~, p] = plantGroundContactTest.vehicle();
            x = [0; 0; -1; 0.1; 0; 0; 1; 0; 0; 0; 0; 0; 0];
            F = [0; 0; -14.7];
            T = [0.001; 0; 0];

            a = plant.rk4Step(x, F, T, testCase.Dt, p);
            c = ground_contact_params().ground_contact_params;
            b = plant.rk4Step(x, F, T, testCase.Dt, p, c);   % far above the ground: no contact

            testCase.verifyEqual(b, a);
        end

        function disarmedVehicleStaysAtRestFor10Seconds(testCase)
            % Issue #18 criterion 1 (and ROADMAP M1): |v| < 1e-6 m/s for 10 s.
            [c, p] = plantGroundContactTest.vehicle();
            x0 = plant.groundRestState(p, c);

            X = plantGroundContactTest.simulate(x0, 10, testCase.Dt, p, c);

            testCase.verifyLessThan(max(vecnorm(X(4:6, :))), 1e-6);
            testCase.verifyLessThan(max(vecnorm(X(11:13, :))), 1e-6);
            testCase.verifyLessThan(max(vecnorm(X(1:3, :) - x0(1:3))), 1e-9, "no creep");
        end

        function slidingVehicleStopsWithinTheCoulombDistance(testCase)
            % Level on the ground, 1 m/s forward (north). Deceleration mu g v / sqrt(v^2 + vs^2): integrating
            % dx = v dv / a gives x = (v0 sqrt(v0^2 + vs^2) + vs^2 asinh(v0/vs)) / (2 mu g) (0.1019 m for plain
            % Coulomb). Pitching under the friction torque moves the load between feet (the net normal force
            % stays W within the vertical rocking): tolerance 1e-4 m, measured difference 4e-5 m.
            [c, p] = plantGroundContactTest.vehicle();
            x0 = plant.groundRestState(p, c);
            x0(4) = 1;

            X = plantGroundContactTest.simulate(x0, 1, testCase.Dt, p, c);
            mu = c.friction_coefficient;
            vs = c.friction_regularization_speed_m_s;
            expected = (sqrt(1 + vs^2) + vs^2 * asinh(1 / vs)) / (2 * mu * p.gravity_m_s2);

            testCase.verifyEqual(X(1, end), expected, "AbsTol", 1e-4);
            testCase.verifyLessThan(vecnorm(X(4:6, end)), 1e-6, "stopped");
            testCase.verifyLessThan(abs(X(2, end)), 1e-9, "no sideways drift");
            testCase.verifyLessThan(abs(X(3, 1) - X(3, end)), 1e-9, "back at the rest height");
        end

        function pushBelowTheFrictionLimitMakesTheVehicleCreep(testCase)
            % Regularised Coulomb has no stiction: a steady push F < mu W gives mu W v / sqrt(v^2 + vs^2) = F,
            % v = vs F / sqrt((mu W)^2 - F^2). Here F = 0.5 mu W: v = vs / sqrt(3). Tolerance 1e-3 relative.
            [c, p] = plantGroundContactTest.vehicle();
            W = p.mass_kg * p.gravity_m_s2;
            mu = c.friction_coefficient;
            vs = c.friction_regularization_speed_m_s;
            x = plant.groundRestState(p, c);
            force = [0.5 * mu * W; 0; 0];

            for k = 1:round(0.2 / testCase.Dt)
                x = plant.rk4Step(x, force, zeros(3, 1), testCase.Dt, p, c);
            end

            testCase.verifyEqual(x(4), vs / sqrt(3), "RelTol", 1e-3);
        end

        function pushAboveTheFrictionLimitAccelerates(testCase)
            % F = 2 mu W (body x, at the centre of mass): a = (F - mu W) / m = mu g, v(0.1 s) = 0.1 mu g.
            % The regularised friction is below mu W by mu W (1 - v/sqrt(v^2 + vs^2)), so the speed is larger by
            % less than vs over the start-up (friction is half of mu W at v = vs/sqrt(3)): tolerance vs.
            [c, p] = plantGroundContactTest.vehicle();
            W = p.mass_kg * p.gravity_m_s2;
            mu = c.friction_coefficient;
            x = plant.groundRestState(p, c);

            for k = 1:round(0.1 / testCase.Dt)
                x = plant.rk4Step(x, [2 * mu * W; 0; 0], zeros(3, 1), testCase.Dt, p, c);
            end

            testCase.verifyEqual(x(4), 0.1 * mu * p.gravity_m_s2, "AbsTol", c.friction_regularization_speed_m_s);
        end

        function spinningOnTheGroundStopsAtTheClosedFormHeading(testCase)
            % Yaw rate r0 = 2 rad/s on the ground. By the symmetry of the four feet (radius rho, normal W/4
            % each) the net horizontal force is zero and the friction torque is mu W rho u/sqrt(u^2 + vs^2)
            % with u = rho r, i.e. r' = -a r / sqrt(r^2 + rs^2), a = mu W rho / Izz, rs = vs / rho. Integrating
            % dpsi = r dr / (-r') gives psi = (r0 sqrt(r0^2 + rs^2) + rs^2 asinh(r0/rs)) / (2 a) = 0.03209 rad.
            % Measured difference 1.9e-9 rad; tolerance 1e-7 rad. The heading must also hold afterwards.
            [c, p] = plantGroundContactTest.vehicle();
            x0 = plant.groundRestState(p, c);
            x0(13) = 2;
            X = plantGroundContactTest.simulate(x0, 0.3, testCase.Dt, p, c);
            rho = norm(c.contact_pos_frd_m(1:2, 1));
            rs = c.friction_regularization_speed_m_s / rho;
            a = c.friction_coefficient * p.mass_kg * p.gravity_m_s2 * rho / p.inertia_kg_m2(3, 3);
            psi = (2 * sqrt(4 + rs^2) + rs^2 * asinh(2 / rs)) / (2 * a);
            yaw = @(k) 2 * atan2(X(10, k), X(7, k));

            testCase.verifyEqual(yaw(size(X, 2)), psi, "AbsTol", 1e-7);
            testCase.verifyEqual(yaw(size(X, 2)), yaw(round(0.2 / testCase.Dt)), "AbsTol", 1e-9, "heading holds");
            testCase.verifyLessThan(vecnorm(X(11:13, end)), 1e-6);
            testCase.verifyLessThan(vecnorm(X(1:3, end) - X(1:3, 1)), 1e-6, "no drift of the centre");
        end

        function dropWithDriftAndSpinSettlesWithoutSpuriousKicks(testCase)
            % 0.5 m drop with 0.1 m/s drift and 0.05 rad/s yaw: at touch-down Fn is about 100 W, so the friction
            % damper is far beyond the explicit-step limit (the reason for the bounds below). Friction can only
            % slow the drift (the maximum stays the initial 0.1 m/s), the vehicle must settle, and the final
            % position must agree with the h/2 run: measured final x for h = 0.25, 0.125, 0.0625, 0.031 ms:
            % 32.016, 31.816, 31.805, 31.793 mm (error against the finest 2.2e-4, 2.3e-5, 1.2e-5 m): a touch-down
            % event error, listed in #34. Bounds 3e-4 m (measured 2.0e-4) and 5e-6 m sideways (measured 2.8e-6 at
            % h, converged value -4e-7: the yaw spin moves the vehicle sideways by that much).
            [c, p] = plantGroundContactTest.vehicle();
            x0 = plant.groundRestState(p, c);
            x0(3) = x0(3) - 0.5;
            x0(4) = 0.1;
            x0(13) = 0.05;
            X = plantGroundContactTest.simulate(x0, 0.6, testCase.Dt, p, c);
            Xh = plantGroundContactTest.simulate(x0, 0.6, testCase.Dt / 2, p, c);

            testCase.verifyLessThanOrEqual(max(vecnorm(X(4:5, :))), 0.1 + 1e-9, "friction does not speed the drift up");
            testCase.verifyLessThan(vecnorm(X(4:6, end)), 1e-6, "settled");
            testCase.verifyLessThan(vecnorm(X(11:13, end)), 1e-6, "rates gone");
            testCase.verifyLessThan(abs(X(1, end) - Xh(1, end)), 3e-4);
            testCase.verifyLessThan(abs(X(2, end)), 5e-6, "almost no sideways drift for a north drift");
        end

        function dropTestTouchesDownAndSettlesWithinTheEnergyBound(testCase)
            % Issue #18 criterion 2. Drop from h = 0.5 m (feet height), level, at rest, 4 s.
            [c, p] = plantGroundContactTest.vehicle();
            n = size(c.contact_pos_frd_m, 2);
            K = n * c.stiffness_n_m;
            W = p.mass_kg * p.gravity_m_s2;
            h = 0.5;
            x0 = plant.groundRestState(p, c);
            x0(3) = c.ground_z_ned_m - c.contact_pos_frd_m(3, 1) - h;   % feet h above the ground

            X = plantGroundContactTest.simulate(x0, 4, testCase.Dt, p, c);
            depth = X(3, :) + c.contact_pos_frd_m(3, 1) - c.ground_z_ned_m;
            dRest = W / K;
            dBound = (W + sqrt(W^2 + 2 * K * W * h)) / K;   % undamped energy bound
            iTouch = find(depth > 0, 1);

            testCase.assertNotEmpty(iTouch, "the vehicle touches down");
            testCase.verifyLessThan(max(depth), dBound, "penetration stays below the undamped energy bound");
            testCase.verifyGreaterThan(max(depth), dRest, "the impact penetrates beyond the rest depth");
            % The ground never pulls, so the damper force k d + c v (negative late in the return stroke) is
            % clamped and the vehicle hops once. Bounds: measured 1 hop, apex 4.9 mm = 1 % of h; the limits
            % (1 hop, 2 % of h) fail if the damping is halved (checked by a deliberate break).
            airborne = depth(iTouch:end) <= 0;
            testCase.verifyLessThanOrEqual(nnz(diff([0, airborne]) == 1), 1, "at most one hop");
            testCase.verifyLessThan(-min(depth(iTouch:end)), 0.02 * h, "rebound apex below 2 % of the drop height");
            testCase.verifyLessThan(vecnorm(X(4:6, end)), 1e-6, "settled");
            testCase.verifyEqual(depth(end), dRest, "RelTol", 1e-6);
            testCase.verifyLessThan(abs(X(1, end)) + abs(X(2, end)), 1e-9, "a level drop stays put horizontally");
        end

        function energyNeverIncreasesDuringTheDrop(testCase)
            [c, p] = plantGroundContactTest.vehicle();
            x0 = plant.groundRestState(p, c);
            x0(3) = x0(3) - 0.5;
            x0(7:10) = frames.quatNormalize([1; 0.05; -0.03; 0]);   % slightly tilted, so rotation takes part
            X = plantGroundContactTest.simulate(x0, 2, testCase.Dt, p, c);

            E = plantGroundContactTest.energy(X, p, c);

            % The model only dissipates, so a gain is integration error at the touch-down kink (the friction
            % damper is stiff, rate*h up to 0.47). Measured single-step gains: 1.59e-8 J at h = 0.25 ms,
            % 2.32e-9 J at h/2, 3.6e-15 J at h/4 (measured with vs = 7 mm/s; machine noise; without friction 1.8e-15 J); E(1) = 8.8 J. Bound 2e-8 J
            % (Advisor agreed on 1.03e-8 / 1.82e-9 measured with vs = 7 mm/s, rule 15; vs = 8 mm/s measures
            % higher but inside the same bounds), and it must shrink with the step (checked at h/2 below).
            testCase.verifyLessThanOrEqual(max(diff(E)), 2e-8, "no step gains more than integration error");
            testCase.verifyLessThan(E(end), E(1));
            Xh = plantGroundContactTest.simulate(x0, 2, testCase.Dt / 2, p, c);
            testCase.verifyLessThanOrEqual(max(diff(plantGroundContactTest.energy(Xh, p, c))), 3e-9, "gain shrinks with the step");
        end

        function tiltedDropSettlesLevel(testCase)
            [c, p] = plantGroundContactTest.vehicle();
            x0 = plant.groundRestState(p, c);
            x0(3) = x0(3) - 0.3;
            x0(7:10) = [cos(0.1); sin(0.1); 0; 0];   % roll 0.2 rad
            X = plantGroundContactTest.simulate(x0, 4, testCase.Dt, p, c);

            testCase.verifyLessThan(vecnorm(X(4:6, end)), 1e-6);
            testCase.verifyLessThan(vecnorm(X(11:13, end)), 1e-6);
            qEnd = frames.quatAlignSign(X(7:10, end), [1; 0; 0; 0]);
            testCase.verifyEqual(qEnd, [1; 0; 0; 0], "AbsTol", 1e-6);
        end
    end

    methods (Static)
        function [c, p] = vehicle()
            c = ground_contact_params().ground_contact_params;
            p = rigid_body_params().rigid_body_params;
        end

        function x = stateAtDepth(depth)
            % Level, at rest, the single foot (r_z = 0.1 m) penetrating by depth (ground at 0).
            x = [0; 0; depth - 0.1; 0; 0; 0; 1; 0; 0; 0; 0; 0; 0];
        end

        function c = withFriction(c)
            c.friction_coefficient = 0.5;
            c.friction_regularization_speed_m_s = 0.01;
        end

        function lambda = fastRate(k, c, m)
            % Fastest eigenvalue magnitude of m x'' + c x' + k x = 0.
            lambda = max(abs(roots([m, c, k])));
        end

        function X = simulate(x, duration, h, p, c)
            n = round(duration / h);
            X = zeros(13, n + 1);
            X(:, 1) = x;
            z = zeros(3, 1);
            for k = 1:n
                x = plant.rk4Step(x, z, z, h, p, c);
                X(:, k + 1) = x;
            end
        end

        function E = energy(X, p, c)
            E = zeros(1, size(X, 2));
            for k = 1:size(X, 2)
                x = X(:, k);
                depth = zeros(1, size(c.contact_pos_frd_m, 2));
                for i = 1:numel(depth)
                    foot = frames.rotateBodyToWorld(x(7:10), c.contact_pos_frd_m(:, i));
                    depth(i) = x(3) + foot(3) - c.ground_z_ned_m;
                end
                E(k) = 0.5 * p.mass_kg * (x(4:6)' * x(4:6)) + 0.5 * x(11:13)' * p.inertia_kg_m2 * x(11:13) ...
                    - p.mass_kg * p.gravity_m_s2 * x(3) + 0.5 * c.stiffness_n_m * sum(max(depth, 0).^2);
            end
        end
    end
end
