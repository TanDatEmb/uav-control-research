classdef loopMassFactorTest < matlab.unittest.TestCase
    % Mass and inertia factors of a scenario (issue #99, ADR-0006 D57, #33 option A): cfg.mass_factor and cfg.inertia_factor
    % scale the MassProperties bus, which the rigid body and the truth acceleration read. Controllers, allocator and
    % estimator keep the nominal values. Factors of 1 are bit-identical to no factor (also tests/runLoopGoldenTest.m).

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
        function factorsScaleTheBusOnly(testCase)
            nominal = rigid_body_params().rigid_body_params;
            cfg = loopMassFactorTest.hover(0.002);
            [p0, ic0] = models.loopSetup(cfg);
            cfg.mass_factor = 1.1;
            cfg.inertia_factor = 1.25;
            [p, ic] = models.loopSetup(cfg);
            testCase.verifyEqual(p.mass_properties.mass_kg, 1.1 * nominal.mass_kg, "RelTol", 1e-15);
            testCase.verifyEqual(p.mass_properties.inertia_kg_m2, 1.25 * nominal.inertia_kg_m2, "RelTol", 1e-15);
            p.mass_properties = p0.mass_properties;
            testCase.verifyEqual(p, p0, "every other parameter keeps its nominal value");
            testCase.verifyEqual(ic, ic0, "the initial conditions do not depend on the factors");
        end

        function unitFactorsAreBitIdentical(testCase)
            cfg = loopMassFactorTest.hover(0.1);
            log = run_loop(cfg);
            cfg.mass_factor = 1;
            cfg.inertia_factor = 1;
            testCase.verifyEqual(run_loop(cfg), log);
        end

        function heavierVehicleFallsAtTheHandValue(testCase)
            % Nominal hover thrust T = m g carries m, so with 1.1 m the vehicle accelerates down at g (1 - 1 / 1.1) =
            % 0.8915136 m/s^2: 0.08915136 m/s after 0.1 s (open position loop, level, constant rotor speed).
            cfg = loopMassFactorTest.hover(0.1);
            cfg.mass_factor = 1.1;
            log = run_loop(cfg);
            testCase.verifyEqual(log.state(end, 6), 0.08915136, "AbsTol", 1e-8);
            testCase.verifyEqual(log.state(end, 4:5), [0 0], "AbsTol", 1e-12);
        end

        function heavierVehicleRollsAtTheHandValue(testCase)
            % 0.1 N m roll for 1 ms, before the first controller reaction (2 ms command delay): p = 0.1 * 0.001 / (1.25 Ixx).
            ixx = rigid_body_params().rigid_body_params.inertia_kg_m2(1, 1);
            cfg = loopMassFactorTest.hover(0.002);
            cfg.inertia_factor = 1.25;
            cfg.external_wrench = struct("force_frd_n", zeros(3, 1), "torque_frd_nm", [0.1; 0; 0]);
            log = run_loop(cfg);
            testCase.verifyEqual(log.time_s(5), 0.001);
            testCase.verifyEqual(log.state(5, 11), 1e-4 / (1.25 * ixx), "RelTol", 1e-9);
        end

        function truthAccelerationUsesTheScaledInertia(testCase)
            % At rest the first torque setpoint is the D term on the roll acceleration of the truth, 0.1 / (f Ixx): with
            % f = 1.25 it is 1 / 1.25 of the nominal one.
            cfg = loopMassFactorTest.hover(0.002);
            cfg.external_wrench = struct("force_frd_n", zeros(3, 1), "torque_frd_nm", [0.1; 0; 0]);
            nominal = run_loop(cfg);
            cfg.inertia_factor = 1.25;
            log = run_loop(cfg);
            testCase.verifyLessThan(nominal.torque_sp(1, 1), -1e-4);
            testCase.verifyEqual(log.torque_sp(1, 1), nominal.torque_sp(1, 1) / 1.25, "RelTol", 1e-12);
        end

        function badFactorsAreRejected(testCase)
            cfg = loopMassFactorTest.hover(0.002);
            for name = ["mass_factor", "inertia_factor"]
                for value = {0, -1, NaN, Inf, [1 1], single(1), "1"}
                    bad = cfg;
                    bad.(name) = value{1};
                    testCase.verifyError(@() models.loopSetup(bad), "loop:config");
                end
            end
        end

        function centreOfGravityOffsetIsRejected(testCase)
            % The L0 rigid body has its centre of gravity at the origin (ADR-0005 D32): an offset must not be dropped silently.
            vehicle = rigid_body_params().rigid_body_params;
            bus = struct("mass_kg", 1, "inertia_kg_m2", eye(3), "cg_frd_m", [0; 0; 0]);
            scaled = plant.withMassProperties(vehicle, bus);
            testCase.verifyEqual(scaled.mass_kg, 1);
            testCase.verifyEqual(scaled.inertia_kg_m2, eye(3));
            testCase.verifyEqual(scaled.gravity_m_s2, vehicle.gravity_m_s2);
            bus.cg_frd_m = [0; 0; 0.01];
            testCase.verifyError(@() plant.withMassProperties(vehicle, bus), "plant:massProperties");
        end
    end

    methods (Static)
        function cfg = hover(duration)
            % Level at rest in the air, rotors at the exact nominal hover speed, rate control only.
            cfg = struct("duration_s", duration, "profile", "x500_corrected", ...
                "initial_state", [0; 0; -10; 0; 0; 0; 1; 0; 0; 0; 0; 0; 0], ...
                "thrust_sp", [0; 0; -loopAttitudeStepTest.hoverThrust("x500_corrected")]);
        end
    end
end
