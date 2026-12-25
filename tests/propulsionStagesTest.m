classdef propulsionStagesTest < matlab.unittest.TestCase
    % The small rotor blocks of the model (ADR-0006 D76): propulsion.escStep, motorElectricalStep, motorMechanicalStep,
    % propellerStep and hubWrench, chained as the model wires them, against the scalar propulsion.rotorStep, which stays
    % the independent reference: every bit equal at every propeller, motor and rotor_body level, with scaled and tilted rotors.

    properties (TestParameter)
        level = {'gzHover', 'gzFull', 'bemt', 'advanceRatioTable'};
        motor = {'gzLag', 'dcMotor'};   % with ESC passThrough and governor
        body = {'reactionOnly', 'momentum'};
        switched = struct("allOff", strings(1, 0), "allOn", ["ground_effect", "vortex_ring", "imbalance"]);
    end

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            for folder = ["src", "tools", "config/vehicle", "config/power"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
        end
    end

    methods (Test)
        function chainEqualsRotorStepBitForBit(testCase, level, motor, body, switched)
            [pr, pp, power] = propulsionStagesTest.parameters(level, motor);
            pp.level.rotor_body = propulsion.RotorBodyModel.(body);
            for name = switched
                pp.(name) = true;
            end
            stream = RandStream("mt19937ar", "Seed", 97);
            n = numel(pr);
            pr(4).omega_max_scale = 0;   % a stopped rotor
            s = propulsion.rotorArrayStepInit(pr, [0; 0.5; 900; 400]);   % from rest, below 1 rad/s, coasting down
            sScalar = s;
            sArray = s;
            for k = 1:500
                command = zeros(16, 1);
                command(1:n) = 1100 * rand(stream, n, 1) .* (rand(stream, n, 1) > 0.05);
                air = propulsionStagesTest.environment(stream);
                [wrench, own, s] = propulsionStagesTest.chain(command, s, air, power, pr, pp);
                [arrayWrench, telemetry, sArray] = propulsion.rotorArrayStep(command, sArray, air, power, pr, pp, 0.00025);
                for i = 1:n
                    [y, sScalar(i)] = propulsion.rotorStep(command(i), sScalar(i), air, power, pr(i), pp, 0.00025);
                    testCase.assertEqual(num2hex([wrench.force_frd_n(:, i); wrench.moment_frd_nm(:, i)]), ...
                        num2hex([y.force_frd_n; y.moment_frd_nm]));
                    for name = string(fieldnames(own))'
                        testCase.assertTrue(isequal(num2hex(double(own.(name)(i))), num2hex(double(y.(name)))), name);
                    end
                end
                testCase.assertTrue(isequaln(arrayWrench, wrench) && isequaln(telemetry, own));
                testCase.assertEqual(s, sScalar);
            end
            testCase.verifyTrue(all(isnan(wrench.force_frd_n(:, n + 1:12)), "all"), "unused slots NaN");
        end

        function badInputsErrorInTheStageThatReadsThem(testCase)
            % The model calls the stages without rotorArrayStep, so each stage checks its own inputs.
            [pr, pp, power] = propulsionStagesTest.parameters("gzFull");
            s = propulsion.rotorArrayStepInit(pr, 0);
            bad = zeros(16, 1);
            bad(2) = NaN;
            testCase.verifyError(@() propulsion.escStep(bad, zeros(12, 1), s, power, pr, pp, 0.00025), "propulsion:input");
            testCase.verifyError(@() propulsion.escStep(zeros(12, 1), zeros(12, 1), s, power, pr, pp, 0.00025), "propulsion:input");
            testCase.verifyError(@() propulsion.escStep(zeros(16, 1), zeros(12, 1), s, power, pr, ...
                rmfield(pp, "SIM_GZ_EC_MAX"), 0.00025), "propulsion:params");
            testCase.verifyError(@() propulsion.motorElectricalStep(zeros(12, 1), zeros(12, 1), zeros(12, 1), ...
                s(1), power, pr, pp), "propulsion:input");
            testCase.verifyError(@() propulsion.motorMechanicalStep(bad(1:12), zeros(12, 1), zeros(12, 1), ...
                s, power, pr, pp, 0.00025), "propulsion:input");
            testCase.verifyError(@() propulsion.motorMechanicalStep(zeros(12, 1), zeros(12, 1), zeros(12, 1), ...
                s, power, pr, pp, 0), "propulsion:input");
            air = propulsionStagesTest.environment(RandStream("mt19937ar", "Seed", 1));
            air.air_velocity_frd_m_s(3) = NaN;
            testCase.verifyError(@() propulsion.propellerStep(zeros(12, 1), air, pr, pp), "propulsion:input");
        end

        function unknownSwitchesError(testCase)
            [pr, pp] = propulsionStagesTest.parameters("gzHover");
            s = propulsion.rotorArrayStepInit(pr, 0);
            for name = ["winding_inductance", "winding_temperature"]
                bad = pp;
                bad.(name) = true;
                testCase.verifyError(@() propulsion.motorElectricalStep(zeros(12, 1), zeros(12, 1), zeros(12, 1), ...
                    s, [], pr, bad), "propulsion:params");
            end
        end

        function badMotorInputsErrorInEveryStage(testCase)
            % Governor and dcMotor: motor constants, bus voltage, speeds and torque. L0 reads none of them (last part).
            [pr, pp, power] = propulsionStagesTest.parameters("gzHover", "dcMotor");
            [~, lag] = propulsionStagesTest.parameters("gzHover", "gzLag");
            s = propulsion.rotorArrayStepInit(pr, 500);
            w = [500 * ones(4, 1); NaN(8, 1)];
            q = [0.03 * ones(4, 1); NaN(8, 1)];
            esc = @(w, s, power, pp, dt) propulsion.escStep(500 * ones(16, 1), w, s, power, pr, pp, dt);
            electrical = @(w, power, pp) propulsion.motorElectricalStep(w, 0.5 * ones(12, 1), w, s, power, pr, pp);
            mechanical = @(q, power, pp) propulsion.motorMechanicalStep(w, 0.5 * ones(12, 1), q, s, power, pr, pp, 0.00025);
            esc(w, s, power, pp, 0.00025);   % the good inputs pass
            electrical(w, power, pp);
            mechanical(q, power, pp);
            noMotor = rmfield(pp, "motor");
            badMotor = pp;
            badMotor.motor.winding_resistance_ohm = 0;
            for bad = {noMotor, badMotor}
                testCase.verifyError(@() esc(w, s, power, bad{1}, 0.00025), "propulsion:params");
                testCase.verifyError(@() electrical(w, power, bad{1}), "propulsion:params");
                testCase.verifyError(@() mechanical(q, power, bad{1}), "propulsion:params");
            end
            for volts = [0, NaN]
                low = struct("bus_voltage_v", volts);
                testCase.verifyError(@() esc(w, s, low, pp, 0.00025), "propulsion:input");
                testCase.verifyError(@() electrical(w, low, pp), "propulsion:input");
                testCase.verifyError(@() mechanical(q, low, pp), "propulsion:input");
            end
            wBad = w;
            wBad(4) = NaN;
            testCase.verifyError(@() esc(wBad, s, power, pp, 0.00025), "propulsion:input");
            testCase.verifyError(@() electrical(wBad, power, pp), "propulsion:input");
            testCase.verifyError(@() mechanical(NaN(12, 1), power, pp), "propulsion:input");
            testCase.verifyError(@() esc(w, s, power, pp, 0), "propulsion:input");
            testCase.verifyError(@() esc(w, s(1), power, pp, 0.00025), "propulsion:input");
            sBad = s;
            sBad(2).esc_integrator = NaN;
            testCase.verifyError(@() esc(w, sBad, power, pp, 0.00025), "propulsion:input");
            for duty = [NaN, -0.1, 1.1]
                d = [0.5; 0.5; duty; 0.5; NaN(8, 1)];
                testCase.verifyError(@() propulsion.motorElectricalStep(w, d, w, s, power, pr, pp), "propulsion:input");
                testCase.verifyError(@() propulsion.motorMechanicalStep(w, d, q, s, power, pr, pp, 0.00025), "propulsion:input");
            end
            testCase.verifyError(@() propulsion.motorElectricalStep(wBad, 0.5 * ones(12, 1), w, s, power, pr, pp), "propulsion:input");
            testCase.verifyError(@() esc(w, s, [power, power], pp, 0.00025), "propulsion:input");
            esc(NaN(12, 1), s, [], lag, 0.00025);
            electrical(w, [], lag);
            propulsion.motorMechanicalStep(w, w, NaN(12, 1), s, [], pr, lag, 0.00025);
        end

        function motorAndEscLevelsGoTogether(testCase)
            [pr, pp, power] = propulsionStagesTest.parameters("gzHover", "gzLag");
            air = propulsionStagesTest.environment(RandStream("mt19937ar", "Seed", 1));
            s = propulsion.rotorArrayStepInit(pr, 500);
            for part = ["motor", "esc"]
                mixed = pp;
                mixed.level.(part) = variant_sets().x500_L1.(part);
                testCase.verifyError(@() propulsion.rotorArrayStep(zeros(16, 1), s, air, power, pr, mixed, 0.00025), "propulsion:params");
                testCase.verifyError(@() propulsion.rotorStep(0, s(1), air, power, pr(1), mixed, 0.00025), "propulsion:params");
                mixed.level = rmfield(pp.level, part);
                testCase.verifyError(@() propulsion.rotorArrayStep(zeros(16, 1), s, air, power, pr, mixed, 0.00025), "propulsion:params");
            end
            [pr, pp] = propulsionStagesTest.parameters("gzHover", "dcMotor");
            testCase.verifyError(@() propulsion.rotorArrayStep(zeros(16, 1), s, air, power, repmat(pr(1), 1, 13), pp, 0.00025), ...
                "propulsion:params");
        end

        function motorLevelOneHoldsHoverWithTheHandValues(testCase)
            % docs/PLANT_ARCHITECTURE.md 7.3: at 769.43 rad/s and 14.8 V the motor takes 8.20 A at duty 0.595, 72.2 W.
            % The governor feedforward holds the speed; the speeds of the unused slots stay NaN.
            entries = rotor_params();
            pr = entries.p_rotor;
            pp = entries.p_propulsion;
            testCase.verifyEqual(pp.motor.governor_kp, 8.26e-4, "RelTol", 1e-3);
            testCase.verifyEqual(pp.motor.governor_ki, 1.32e-2, "RelTol", 2e-3);
            testCase.verifyEqual(pp.motor.rotor_inertia_kg_m2, 3.1966e-5, "RelTol", 1e-4);
            power = power_params().power_params;
            testCase.verifyEqual(power.bus_voltage_v, 14.8, "the voltage of the gain design in rotor_params");
            pp.level.motor = propulsion.MotorModel.dcMotor;
            pp.level.esc = propulsion.EscModel.governor;
            air = propulsionStagesTest.environment(RandStream("mt19937ar", "Seed", 1));
            omega = 769.4325725;
            s = propulsion.rotorArrayStepInit(pr, omega);
            for k = 1:400
                [~, telemetry, s] = propulsion.rotorArrayStep(omega * ones(16, 1), s, air, power, pr, pp, 0.00025);
            end
            testCase.verifyEqual(telemetry.rotor_speed_rad_s(1:4), omega * ones(4, 1), "AbsTol", 1e-9);
            testCase.verifyEqual(telemetry.motor_current_a(1:4), 8.20 * ones(4, 1), "AbsTol", 0.005);
            testCase.verifyEqual(telemetry.esc_duty(1:4), 0.595 * ones(4, 1), "AbsTol", 5e-4);
            testCase.verifyEqual(14.8 * telemetry.battery_current_a(1:4), 72.2 * ones(4, 1), "AbsTol", 0.05);
            testCase.verifyTrue(all(isnan(telemetry.rotor_speed_rad_s(5:12)) & isnan(telemetry.esc_duty(5:12))));
        end

        function windmillingAtLowSpeedStaysBounded(testCase)
            % A negative propeller torque held as Q / omega^2 near 1 rad/s would feed the speed back into itself: from rest
            % one step of 0.25 ms at 20 A adds at most (K_t 20 A + 0.1 N m) / J_r dt = 2.4 rad/s.
            [pr, pp, power] = propulsionStagesTest.parameters("gzHover", "dcMotor");
            q = [-0.1 * ones(4, 1); NaN(8, 1)];
            for omega = [0.5, 1.01, 10, 49, 51]
                s = propulsion.rotorArrayStepInit(pr, omega);
                [~, duty] = propulsion.escStep(500 * ones(16, 1), omega * ones(12, 1), s, power, pr, pp, 0.00025);
                speed = propulsion.motorMechanicalStep(500 * ones(12, 1), duty, q, s, power, pr, pp, 0.00025);
                testCase.verifyGreaterThan(speed(1:4), omega);
                testCase.verifyLessThan(speed(1:4) - omega, 2.6);
            end
        end

        function accelerationIsTheSpeedChangeOverTheStep(testCase)
            % Speeding up, slowing down and at the reference; both motor levels, NaN after the last rotor.
            dt = 0.00025;
            for motor = ["gzLag", "dcMotor"]
                [pr, pp, power] = propulsionStagesTest.parameters("gzHover", motor);
                s = propulsion.rotorArrayStepInit(pr, 600);
                reference = [700; 500; 600; 800; NaN(8, 1)];
                duty = [0.9; 0.1; 0.5; 0.6; NaN(8, 1)];
                [speed, ~, acceleration] = propulsion.motorMechanicalStep(reference, duty, [0.05 * ones(4, 1); NaN(8, 1)], s, ...
                    power, pr, pp, dt);
                testCase.verifyEqual(acceleration, (speed - 600) / dt, motor);
                testCase.verifyGreaterThan(acceleration(1), 0, motor);
                testCase.verifyLessThan(acceleration(2), 0, motor);
                testCase.verifyTrue(all(isnan(acceleration(5:12))), motor);
                for badStep = [0, -dt, NaN]
                    testCase.verifyError(@() propulsion.motorMechanicalStep(reference, duty, zeros(12, 1), s, power, pr, pp, badStep), ...
                        "propulsion:input", motor);
                end
            end
        end

        function motorLoadIsTheTorqueOfThePropeller(testCase)
            % The shaft gets the torque of its own slot: 20 % more torque on rotor 3 slows only rotor 3 (duty held by one step).
            [pr, pp, power] = propulsionStagesTest.parameters("gzHover", "dcMotor");
            s = propulsion.rotorArrayStepInit(pr, 700);
            q = [0.06 * ones(4, 1); NaN(8, 1)];
            step = @(q) propulsion.motorMechanicalStep(700 * ones(12, 1), 0.55 * ones(12, 1), q, s, power, pr, pp, 0.00025);
            before = step(q);
            q(3) = 1.2 * q(3);
            change = step(q) - before;
            testCase.verifyEqual(change([1 2 4]), zeros(3, 1));
            testCase.verifyEqual(change(3), -0.012 / pp.motor.rotor_inertia_kg_m2 * 0.00025, "RelTol", 0.01);
        end
    end

    methods (Static)
        function [wrench, telemetry, s] = chain(command, s, air, power, pr, pp)
            before = [s.omega_rad_s]';
            [~, torqueBefore] = propulsion.propellerStep(before, air, pr, pp);
            [reference, duty, s] = propulsion.escStep(command, before, s, power, pr, pp, 0.00025);
            [reference, current, batteryCurrent, temperature] = propulsion.motorElectricalStep(reference, duty, before, s, ...
                power, pr, pp);
            [speed, angle, acceleration, s] = propulsion.motorMechanicalStep(reference, duty, torqueBefore, s, power, pr, pp, 0.00025);
            [thrust, torque, drag, rolling, valid] = propulsion.propellerStep(speed, air, pr, pp);
            thrust = propulsion.groundEffectStep(thrust, air, pr, pp);
            valid = propulsion.vortexRingStep(speed, air, valid, pr, pp);
            imbalance = propulsion.imbalanceStep(speed, angle, pr, pp);
            wrench = propulsion.hubWrench(thrust, torque, drag, rolling, imbalance, speed, acceleration, air, pr, pp);
            telemetry = struct("rotor_speed_rad_s", speed, "rotor_thrust_n", thrust, "motor_current_a", current, ...
                "battery_current_a", batteryCurrent, "esc_duty", duty, "winding_temperature_degc", temperature, ...
                "propeller_model_valid", valid);
        end

        function [pr, pp, power] = parameters(level, motor)
            if nargin < 2, motor = "gzLag"; end
            r = rotor_params();
            pr = r.p_rotor;
            pp = r.p_propulsion;
            pp.level.propeller = propulsion.PropellerModel.(level);
            pp.level.motor = propulsion.MotorModel.(motor);
            power = power_params().power_params;
            if motor == "dcMotor"
                pp.level.esc = propulsion.EscModel.governor;
                power.bus_voltage_v = 12.6;   % not the 14.8 V of config/, so a voltage written into a stage shows
            end
            for i = 1:numel(pr)   % rotors that differ, one with a tilted unit axis
                pr(i).thrust_scale = 1 - 0.05 * i;
                pr(i).torque_scale = 1 + 0.03 * i;
                pr(i).time_constant_scale = 1 + 0.1 * i;
                pr(i).omega_max_scale = 1 - 0.02 * i;
            end
            pr(2).axis_frd = [0.6; 0; -0.8];
        end

        function air = environment(stream)
            air = struct("air_density_kg_m3", 1 + 0.3 * rand(stream), "air_velocity_frd_m_s", 10 * randn(stream, 3, 1), ...
                "body_rates_frd_rad_s", 3 * randn(stream, 3, 1), "height_agl_m", 1.5 * rand(stream), ...   % both sides of 8 R = 1.12 m
                "down_axis_frd", [0; 0.6; 0.8]);
        end
    end
end
