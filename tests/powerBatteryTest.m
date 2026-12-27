classdef powerBatteryTest < matlab.unittest.TestCase
    % Battery levels (issue #61, docs/PLANT_ARCHITECTURE.md 10.1 and 10.5): power.batteryStep, power.batteryStepInit,
    % power.openCircuitVoltage, power.checkFeedbackGain, propulsion.batteryCurrentSum and config/power/battery_params.m.
    % In the loop: tests/loopBatteryTest.m and tests/modelVariantTest.m. Pack values typed here: 4S, R_pack = 4 * 3 mOhm + 4 mOhm = 16 mOhm, Q = 5 Ah.

    properties (Constant)
        Dt = 0.00025;
    end

    properties (TestParameter)
        Parallel = {1, 2};
    end

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            for folder = ["src", "config/power", "config/vehicle"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
        end
    end

    methods (Test)
        function defaultLevelIsTheConstantOfToday(testCase)
            p = battery_params().battery_params;
            testCase.verifyEqual(p.level.battery, power.BatteryModel.idealSource);
            s0 = power.batteryStepInit(p);
            testCase.verifyEqual(s0, struct("state_of_charge", 1, "polarization_voltage_v", 0, "temperature_degc", 25));
            for current = [0, 18, 500, -3]
                [bus, soc, s] = power.batteryStep(current, s0, p, testCase.Dt);
                testCase.verifyEqual(bus, struct("bus_voltage_v", 14.8));
                testCase.verifyEqual(bus.bus_voltage_v, power_params().power_params.bus_voltage_v);
                testCase.verifyEqual(soc, 1);
                testCase.verifyEqual(s, s0, "the state is held");
            end
        end

        function constantCurrentCountsTheCharge(testCase, Parallel)
            p = powerBatteryTest.level("rint");
            p.cells_in_parallel = Parallel;
            p.initial_state_of_charge = 0.95;
            resistance = 4 / Parallel * 3e-3 + 4e-3;
            s = power.batteryStepInit(p);
            for k = 0:4000
                [bus, soc, s] = power.batteryStep(18, s, p, testCase.Dt);
                if any(k == [0, 1, 4000])
                    expected = 0.95 - 18 * k * testCase.Dt / (3600 * Parallel * 5);
                    testCase.verifyEqual(soc, expected, "RelTol", 1e-12);
                    ocv = powerBatteryTest.between(0.9, 1, expected);
                    testCase.verifyEqual(bus.bus_voltage_v, 4 * ocv - resistance * 18, "RelTol", 1e-12);
                end
            end
            testCase.verifyEqual(s.polarization_voltage_v, 0, "L1 has no polarization");
        end

        function currentStepChargesThePolarizationVoltage(testCase, Parallel)
            % V_1(t) = R_1,pack i_pack (1 - exp(-t / tau_1)); after 30 s at 1 ms: 63 % of 4 / N_p * 1.8 mOhm * 20 A.
            p = powerBatteryTest.level("thevenin");
            p.cells_in_parallel = Parallel;
            settled = 4 / Parallel * 1.8e-3 * 20;
            s = power.batteryStepInit(p);
            for k = 1:30000
                before = s.polarization_voltage_v;
                [bus, soc, s] = power.batteryStep(20, s, p, 1e-3);
                if any(k == [1, 2, 1000, 30000])
                    testCase.verifyEqual(s.polarization_voltage_v, -settled * expm1(-k * 1e-3 / 30), "RelTol", 1e-12);
                    expected = 4 * power.openCircuitVoltage(soc, p) - (4 / Parallel * 3e-3 + 4e-3) * 20 - before;
                    testCase.verifyEqual(bus.bus_voltage_v, expected, "RelTol", 1e-12);
                end
            end
        end

        function noPolarizationResistanceEqualsLevelOne(testCase)
            second = powerBatteryTest.level("thevenin");
            second.polarization_resistance_cell_ohm = 0;
            first = powerBatteryTest.level("rint");
            s1 = power.batteryStepInit(first);
            s2 = s1;
            for k = 1:500
                current = 20 * sin(k / 30) + 5;
                [bus1, ~, s1] = power.batteryStep(current, s1, first, 0.1);
                [bus2, ~, s2] = power.batteryStep(current, s2, second, 0.1);
                testCase.verifyEqual(bus2, bus1);
            end
            testCase.verifyEqual(s2, s1);
        end

        function openCircuitVoltageFollowsTheTable(testCase)
            p = powerBatteryTest.level("rint");
            soc = p.ocv_soc_breakpoints;
            for k = 1:numel(soc)
                testCase.verifyEqual(power.openCircuitVoltage(soc(k), p), p.ocv_cell_v(k));
            end
            % Chen 2006, by hand: 2.654 V empty, 4.1029 V full, 3.685 + 0.1078 - 0.02945 + 0.0400125 = 3.8033625 V at one half.
            testCase.verifyEqual(power.openCircuitVoltage(0, p), 2.654, "AbsTol", 1e-12);
            testCase.verifyEqual(power.openCircuitVoltage(1, p), 4.1029, "AbsTol", 1e-12);
            testCase.verifyEqual(power.openCircuitVoltage(0.5, p), 3.8033625, "AbsTol", 1e-7);
            middle = power.openCircuitVoltage(0.55, p);
            testCase.verifyEqual(middle, (p.ocv_cell_v(12) + p.ocv_cell_v(13)) / 2, "AbsTol", 1e-12);
            testCase.verifyGreaterThan(diff(arrayfun(@(x) power.openCircuitVoltage(x, p), 0:0.001:1)), 0);
            testCase.verifyEqual(power.openCircuitVoltage(-0.2, p), p.ocv_cell_v(1));
            testCase.verifyEqual(power.openCircuitVoltage(1.2, p), p.ocv_cell_v(end));
            testCase.verifyEqual(power.openCircuitVoltage(NaN, p), NaN, "a NaN is not hidden");
        end

        function tableErrorStaysSmall(testCase)
            % docs 10.2: at most 16 mV per cell, 5.4 mV above SOC 0.1.
            p = powerBatteryTest.level("rint");
            x = 0:0.0005:1;
            formula = -1.031 * exp(-35 * x) + 3.685 + 0.2156 * x - 0.1178 * x.^2 + 0.3201 * x.^3;
            gap = abs(arrayfun(@(value) power.openCircuitVoltage(value, p), x) - formula);
            testCase.verifyLessThan(max(gap), 0.016);
            testCase.verifyLessThan(max(gap(x >= 0.1)), 0.0055);
        end

        function chargingRaisesChargeAndVoltage(testCase)
            p = powerBatteryTest.level("thevenin");
            p.initial_state_of_charge = 0.5;
            s0 = power.batteryStepInit(p);
            rest = power.batteryStep(0, s0, p, 1);
            [bus, ~, s] = power.batteryStep(-10, s0, p, 1);
            testCase.verifyGreaterThan(bus.bus_voltage_v, rest.bus_voltage_v);
            testCase.verifyGreaterThan(s.state_of_charge, 0.5);
            testCase.verifyLessThan(s.polarization_voltage_v, 0);
        end

        function brakingCurrentOnAFullPackKeepsTheTableEnd(testCase)
            % Braking rotors return current (negative battery_current_a). The charge counts on above 1 (design 10.1: the state
            % is not limited, so the same charge drawn later brings it back), the open-circuit voltage stays at full charge.
            p = powerBatteryTest.level("rint");
            current = propulsion.batteryCurrentSum([-6; 2; -3; 1; nan(8, 1)], rotor_params().p_rotor);
            testCase.verifyEqual(current, -6);
            [bus, ~, s] = power.batteryStep(current, power.batteryStepInit(p), p, 1);
            testCase.verifyEqual(bus.bus_voltage_v, 4 * 4.1029 + 0.016 * 6, "RelTol", 1e-12);
            testCase.verifyEqual(s.state_of_charge, 1 + 6 / 18000, "RelTol", 1e-12);
            [bus, ~, s] = power.batteryStep(-current, s, p, 1);
            testCase.verifyEqual(bus.bus_voltage_v, 4 * 4.1029 - 0.016 * 6, "RelTol", 1e-12);
            testCase.verifyEqual(s.state_of_charge, 1, "RelTol", 1e-12);
        end

        function anEmptyPackKeepsCounting(testCase)
            p = powerBatteryTest.level("rint");
            p.initial_state_of_charge = 0;
            [bus, ~, s] = power.batteryStep(18, power.batteryStepInit(p), p, 1);
            testCase.verifyLessThan(s.state_of_charge, 0);
            testCase.verifyEqual(power.batteryStep(18, s, p, 1), bus, "the voltage stays at the end of the table");
        end

        function energyBalanceCloses(testCase, Parallel)
            % Terminal energy plus ohmic loss = energy of the open-circuit voltage: 3600 N_p Q N_s x integral of the table, which is
            % piecewise linear (trapezoids on its own breakpoints). From full to 10 %, 18 A.
            p = powerBatteryTest.level("rint");
            p.cells_in_parallel = Parallel;
            resistance = 4 / Parallel * 3e-3 + 4e-3;
            dt = 0.05 * Parallel;
            steps = round(0.9 * 3600 * 5 / 18 / 0.05);
            s = power.batteryStepInit(p);
            voltage = zeros(1, steps + 1);
            for k = 1:steps + 1
                [bus, soc, s] = power.batteryStep(18, s, p, dt);
                voltage(k) = bus.bus_voltage_v;
            end
            testCase.assertEqual(soc, 0.1, "AbsTol", 1e-10);
            used = p.ocv_soc_breakpoints >= 0.1 - 1e-12;
            stored = 3600 * Parallel * 5 * 4 * trapz(p.ocv_soc_breakpoints(used), p.ocv_cell_v(used));
            delivered = trapz(voltage) * dt * 18 + resistance * 18^2 * steps * dt;
            testCase.verifyEqual(delivered, stored, "RelTol", 1e-6);
        end

        function delayedCurrentLoopShrinksAtTheComputedGain(testCase)
            % Full duty, 1400 rad/s held, charge held at 1, motor current 11.5 A (no limit): a voltage error returns times -0.64.
            p = powerBatteryTest.level("rint");
            windingResistance = 0.10;
            backEmf = 60 / (2 * pi * 920);
            gain = power.checkFeedbackGain(p, windingResistance, 1, 4);
            testCase.verifyEqual(gain, 0.64, "RelTol", 1e-12);
            s = power.batteryStepInit(p);
            settled = (4 * 4.1029 + 0.016 * 4 * backEmf * 1400 / windingResistance) / 1.64;
            testCase.verifyEqual((settled - backEmf * 1400) / windingResistance, 11.5, "AbsTol", 0.05);
            voltage = settled + 0.5;
            for k = 1:15
                current = 4 * (voltage - backEmf * 1400) / windingResistance;
                next = power.batteryStep(current, s, p, testCase.Dt).bus_voltage_v;
                testCase.verifyEqual(next - settled, -gain * (voltage - settled), "AbsTol", 1e-9);
                voltage = next;
            end
        end

        function chargeLimitsTheFullDutySpeed(testCase)
            % Four rotors at duty 1, charge held (docs/PLANT_ARCHITECTURE.md 10.5): steady speed from the sagging voltage.
            propulsionParams = rotor_params().p_propulsion;
            motor = propulsionParams.motor;
            expected = [0.2, 1153; 0.01, 948]';
            for row = expected
                p = powerBatteryTest.level("rint");
                p.initial_state_of_charge = row(1);
                s = power.batteryStepInit(p);
                omega = 900;
                current = 0;
                for k = 1:4000
                    voltage = power.batteryStep(current, s, p, testCase.Dt).bus_voltage_v;
                    [~, each] = propulsion.dcMotorCurrent(1, false, voltage, omega, motor);
                    omega = propulsion.dcMotorSpeedStep(omega, 1, false, voltage, propulsionParams.rotor_moment_coeff_nm_s2, ...
                        motor, testCase.Dt);
                    current = 4 * each;
                end
                testCase.verifyEqual(omega, row(2), "RelTol", 0.01);
            end
        end

        function packsThatOscillateAreRejected(testCase)
            p = powerBatteryTest.level("rint");
            testCase.verifyError(@() power.checkFeedbackGain(p, 0.10, 1, 8), "power:feedbackGain");   % 1.28
            testCase.verifyEqual(power.checkFeedbackGain(p, 0.10, 0.95, 4), 0.64 / 0.95, "RelTol", 1e-12);
            p.wiring_resistance_ohm = 0.013 - 1e-6;   % 25 mOhm is the limit
            testCase.verifyLessThan(power.checkFeedbackGain(p, 0.10, 1, 4), 1);
            p.wiring_resistance_ohm = 0.013 + 1e-6;
            testCase.verifyError(@() power.checkFeedbackGain(p, 0.10, 1, 4), "power:feedbackGain");
            p.level.battery = power.BatteryModel.thevenin;
            testCase.verifyError(@() power.checkFeedbackGain(p, 0.10, 1, 4), "power:feedbackGain");
            exact = p;
            exact.ohmic_resistance_cell_ohm = 0;
            exact.wiring_resistance_ohm = 0.25;
            testCase.verifyError(@() power.checkFeedbackGain(exact, 1, 1, 4), "power:feedbackGain", "a gain of exactly 1");
            parallel = powerBatteryTest.level("rint");
            parallel.cells_in_parallel = 2;   % 4 / 2 * 3 mOhm + 4 mOhm = 10 mOhm
            testCase.verifyEqual(power.checkFeedbackGain(parallel, 0.10, 1, 4), 0.40, "RelTol", 1e-12);
            parallel.wiring_resistance_ohm = NaN;
            testCase.verifyError(@() power.checkFeedbackGain(parallel, 0.10, 1, 4), "power:params");
            p.level.battery = power.BatteryModel.idealSource;
            testCase.verifyEqual(power.checkFeedbackGain(p, 0.10, 1, 8), 0, "a constant voltage has no loop");
            for bad = {{0, 1, 4}, {0.1, 0, 4}, {0.1, 1.1, 4}, {0.1, 1, 2.5}, {NaN, 1, 4}}
                testCase.verifyError(@() power.checkFeedbackGain(p, bad{1}{:}), "power:params");
            end
        end

        function currentSumUsesTheRotorsOnly(testCase)
            rotors = rotor_params().p_rotor;
            current = [1; 2; 4; 8; nan(8, 1)];
            testCase.verifyEqual(propulsion.batteryCurrentSum(current, rotors), 15);
            current(3) = NaN;
            testCase.verifyEqual(propulsion.batteryCurrentSum(current, rotors), NaN, "a NaN of a real rotor shows");
            testCase.verifyEqual(propulsion.batteryCurrentSum((1:12)', repmat(rotors(1), 1, 12)), 78);
        end

        function badParametersAreRejected(testCase)
            bad = {"cells_in_series", 0; "cells_in_series", 3.5; "cells_in_parallel", NaN; "bus_voltage_v", 0; ...
                "cell_capacity_ah", -5; "cell_capacity_ah", single(5); "polarization_time_constant_s", 0; ...
                "ohmic_resistance_cell_ohm", -1e-3; "wiring_resistance_ohm", Inf; "polarization_resistance_cell_ohm", [1 2]; ...
                "initial_state_of_charge", 1.01; "initial_state_of_charge", -0.01};
            for k = 1:size(bad, 1)
                p = battery_params().battery_params;
                p.(bad{k, 1}) = bad{k, 2};
                testCase.verifyError(@() power.batteryStepInit(p), "power:params", bad{k, 1});
            end
            p = battery_params().battery_params;
            p.level.battery = 1;   % a number is not a level
            testCase.verifyError(@() power.batteryStepInit(p), "power:params");
            tables = {{[0 0.5 1], [3 3.5]}, {[0 0.5 0.5 1], [3 3.4 3.5 4]}, {[0 0.5 1], [3 3.6 3.5]}, {[0 0.9], [3 4]}, {[0 1], [3 NaN]}};
            for table = tables
                p = battery_params().battery_params;
                p.ocv_soc_breakpoints = table{1}{1};
                p.ocv_cell_v = table{1}{2};
                testCase.verifyError(@() power.batteryStepInit(p), "power:params");
            end
        end
    end

    methods (Static)
        function p = level(name)
            p = battery_params().battery_params;
            p.level.battery = power.BatteryModel.(name);
        end

        function v = between(low, high, soc)
            %BETWEEN Straight line between the values of the formula at two breakpoints.
            formula = @(x) -1.031 * exp(-35 * x) + 3.685 + 0.2156 * x - 0.1178 * x^2 + 0.3201 * x^3;
            v = formula(low) + (formula(high) - formula(low)) * (soc - low) / (high - low);
        end
    end
end
