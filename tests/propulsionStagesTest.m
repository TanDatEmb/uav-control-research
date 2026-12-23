classdef propulsionStagesTest < matlab.unittest.TestCase
    % The small rotor blocks of the model (ADR-0006 D76): propulsion.escStep, motorElectricalStep, motorMechanicalStep,
    % propellerStep and hubWrench, chained as the model wires them, against the scalar propulsion.rotorStep, which stays
    % the independent reference: every bit equal at every propeller level, with scaled and tilted rotors.

    properties (TestParameter)
        level = {'gzHover', 'gzFull', 'bemt', 'advanceRatioTable'};
    end

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            for folder = ["src", "config/vehicle", "config/power"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
        end
    end

    methods (Test)
        function chainEqualsRotorStepBitForBit(testCase, level)
            [pr, pp, power] = propulsionStagesTest.parameters(level);
            stream = RandStream("mt19937ar", "Seed", 97);
            n = numel(pr);
            s = propulsion.rotorArrayStepInit(pr, 400);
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
            testCase.verifyError(@() propulsion.escStep(bad, pr, pp), "propulsion:input");
            testCase.verifyError(@() propulsion.escStep(zeros(12, 1), pr, pp), "propulsion:input");
            testCase.verifyError(@() propulsion.escStep(zeros(16, 1), pr, rmfield(pp, "SIM_GZ_EC_MAX")), "propulsion:params");
            testCase.verifyError(@() propulsion.motorElectricalStep(zeros(12, 1), s(1), power, pr, pp), "propulsion:input");
            testCase.verifyError(@() propulsion.motorMechanicalStep(bad(1:12), s, pr, pp, 0.00025), "propulsion:input");
            testCase.verifyError(@() propulsion.motorMechanicalStep(zeros(12, 1), s, pr, pp, 0), "propulsion:input");
            air = propulsionStagesTest.environment(RandStream("mt19937ar", "Seed", 1));
            air.air_velocity_frd_m_s(3) = NaN;
            testCase.verifyError(@() propulsion.propellerStep(zeros(12, 1), air, pr, pp), "propulsion:input");
        end

        function unknownSwitchesError(testCase)
            [pr, pp] = propulsionStagesTest.parameters("gzHover");
            air = propulsionStagesTest.environment(RandStream("mt19937ar", "Seed", 1));
            s = propulsion.rotorArrayStepInit(pr, 0);
            for name = ["ground_effect", "vortex_ring", "imbalance"]
                bad = pp;
                bad.(name) = true;
                testCase.verifyError(@() propulsion.propellerStep(zeros(12, 1), air, pr, bad), "propulsion:params");
            end
            for name = ["winding_inductance", "winding_temperature"]
                bad = pp;
                bad.(name) = true;
                testCase.verifyError(@() propulsion.motorElectricalStep(zeros(12, 1), s, [], pr, bad), "propulsion:params");
            end
        end
    end

    methods (Static)
        function [wrench, telemetry, s] = chain(command, s, air, power, pr, pp)
            [reference, duty] = propulsion.escStep(command, pr, pp);
            [reference, current, batteryCurrent, temperature] = propulsion.motorElectricalStep(reference, s, power, pr, pp);
            [speed, s] = propulsion.motorMechanicalStep(reference, s, pr, pp, 0.00025);
            [thrust, torque, drag, rolling, valid] = propulsion.propellerStep(speed, air, pr, pp);
            wrench = propulsion.hubWrench(thrust, torque, drag, rolling, pr, pp);
            telemetry = struct("rotor_speed_rad_s", speed, "rotor_thrust_n", thrust, "motor_current_a", current, ...
                "battery_current_a", batteryCurrent, "esc_duty", duty, "winding_temperature_degc", temperature, ...
                "propeller_model_valid", valid);
        end

        function [pr, pp, power] = parameters(level)
            r = rotor_params();
            pr = r.p_rotor;
            pp = r.p_propulsion;
            pp.level.propeller = propulsion.PropellerModel.(level);
            power = power_params().power_params;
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
                "body_rates_frd_rad_s", 3 * randn(stream, 3, 1), "height_agl_m", 5, "down_axis_frd", [0; 0; 1]);
        end
    end
end
