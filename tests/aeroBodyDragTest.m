classdef aeroBodyDragTest < matlab.unittest.TestCase
    % Body drag (issue #63, docs/PLANT_ARCHITECTURE.md 11.2 and 11.4): aero.bodyDrag and config/vehicle/body_aero_params.m.
    % Not wired into the model yet.

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            for folder = ["src", "config/vehicle"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
        end
    end

    methods (Test)
        function defaultLevelGivesNoForce(testCase)
            p = body_aero_params().body_aero_params;
            testCase.verifyEqual(p.level.body_aero, aero.BodyAeroModel.none);
            testCase.verifyEqual(aero.bodyDrag(aeroBodyDragTest.air([10; -5; 3]), p), ...
                struct("force_frd_n", zeros(3, 1), "torque_frd_nm", zeros(3, 1)));
        end

        function configHoldsTheApprovedEstimates(testCase)
            testCase.verifyEqual(body_aero_params().body_aero_params.drag_area_m2, [0.020; 0.020; 0.040]);
        end

        function forcePerAxisMatchesHandValues(testCase)
            % 0.5 * 1.225 * 0.02 * 10^2 = 1.225 N along x and y, 2.45 N along z, against the air velocity.
            p = aeroBodyDragTest.quadratic();
            for axis = 1:3
                for direction = [1, -1]
                    v = zeros(3, 1);
                    v(axis) = 10 * direction;
                    expected = zeros(3, 1);
                    expected(axis) = -direction * 1.225 * max(1, axis - 1);
                    wrench = aero.bodyDrag(aeroBodyDragTest.air(v), p);
                    testCase.verifyEqual(wrench.force_frd_n, expected, "AbsTol", 1e-12);
                    testCase.verifyEqual(wrench.torque_frd_nm, zeros(3, 1));
                end
            end
        end

        function speedOfAllAxesScalesEachAxis(testCase)
            % |v| = 7 for v = [2; 3; 6]: F = -0.5 * 0.9 * 7 * [0.02 * 2; 0.02 * 3; 0.04 * 6]. A |v_i| v_i law gives other numbers.
            air = aeroBodyDragTest.air([2; 3; 6]);
            air.air_density_kg_m3 = 0.9;
            testCase.verifyEqual(aero.bodyDrag(air, aeroBodyDragTest.quadratic()).force_frd_n, ...
                -[0.126; 0.189; 0.756], "AbsTol", 1e-12);
        end

        function equalAreasOpposeTheAirVelocityInEveryDirection(testCase)
            p = aeroBodyDragTest.quadratic();
            p.drag_area_m2 = [0.03; 0.03; 0.03];
            stream = RandStream("mt19937ar", "Seed", 63);
            for k = 1:50
                direction = randn(stream, 3, 1);
                direction = direction / norm(direction);
                force = aero.bodyDrag(aeroBodyDragTest.air(8 * direction), p).force_frd_n;
                testCase.verifyEqual(force, -0.5 * 1.225 * 0.03 * 64 * direction, "AbsTol", 1e-12);
            end
        end

        function dragNeverAddsEnergy(testCase)
            p = aeroBodyDragTest.quadratic();
            stream = RandStream("mt19937ar", "Seed", 64);
            for k = 1:200
                v = 10 * randn(stream, 3, 1);
                testCase.verifyLessThan(v' * aero.bodyDrag(aeroBodyDragTest.air(v), p).force_frd_n, 0);
            end
            testCase.verifyEqual(aero.bodyDrag(aeroBodyDragTest.air(zeros(3, 1)), p).force_frd_n, zeros(3, 1));
        end

        function verticalFallFollowsTheTanhLaw(testCase)
            % No rotors, level: v = v_t tanh(g t / v_t), v_t = sqrt(2 m g / (rho C_D A)) = 28.7 m/s. The drag is part of every
            % RK4 stage here, so the integration error does not hide an error of the force.
            p = aeroBodyDragTest.quadratic();
            vehicle = rigid_body_params().rigid_body_params;
            g = vehicle.gravity_m_s2;
            terminal = sqrt(2 * vehicle.mass_kg * g / (1.225 * 0.040));
            testCase.verifyEqual(terminal, 28.7, "AbsTol", 0.05);
            slope = @(x) plant.rigidBodyDerivative(x, aeroBodyDragTest.force(x, p), zeros(3, 1), vehicle);
            dt = 0.01;
            x = [zeros(6, 1); 1; zeros(6, 1)];
            for k = 1:1000
                k1 = slope(x);
                k2 = slope(x + dt / 2 * k1);
                k3 = slope(x + dt / 2 * k2);
                k4 = slope(x + dt * k3);
                x = x + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4);
                if any(k == [100, 300, 1000])
                    testCase.verifyEqual(x(6), terminal * tanh(g * k * dt / terminal), "RelTol", 1e-6);
                end
            end
        end
    end

    methods (Static)
        function p = quadratic()
            p = body_aero_params().body_aero_params;
            p.level.body_aero = aero.BodyAeroModel.quadraticDrag;
        end

        function rotor_environment = air(air_velocity_frd_m_s)
            rotor_environment = struct("air_density_kg_m3", 1.225, "air_velocity_frd_m_s", air_velocity_frd_m_s, ...
                "body_rates_frd_rad_s", zeros(3, 1), "height_agl_m", 100, "down_axis_frd", [0; 0; 1]);
        end

        function force_frd_n = force(x, p)
            force_frd_n = aero.bodyDrag(plant.rotorEnvironment(x, zeros(3, 1), 1.225, 0), p).force_frd_n;
        end
    end
end
