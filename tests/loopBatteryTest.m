classdef loopBatteryTest < matlab.unittest.TestCase
    % Battery in tools/run_loop.m (issue #61, docs/PLANT_ARCHITECTURE.md 10.3 to 10.5). The functions: tests/powerBatteryTest.m;
    % the model: tests/modelVariantTest.m; level idealSource: tests/runLoopGoldenTest.m.

    properties (TestParameter)
        level = {'rint', 'thevenin'}
    end

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            for folder = ["src", "tools", "tests", "config", "config/vehicle", "config/alloc", "config/ctrl", "config/estimator", ...
                    "config/profiles", "config/env", "config/power", "config/scenario"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
        end
    end

    methods (Static)
        function c = scenarioCase(name)
            cases = first_flight_cases();
            c = cases([cases.name] == name);
        end

        function [bus, soc, s] = recordedStep(current, s, p_battery, dt)
            % Called from a changed row of the table (public, because run_loop evaluates the call).
            [bus, soc, s] = power.batteryStep(current, s, p_battery, dt);
            loopBatteryTest.record([current, bus.bus_voltage_v, soc]);
        end

        function total = recordedSum(current, p_rotor)
            total = propulsion.batteryCurrentSum(current, p_rotor);
            loopBatteryTest.record(total);
        end

        function rows = record(row)
            % Keeps every row; without an argument it returns them and starts again.
            persistent kept
            if nargin == 0
                rows = kept;
                kept = {};
            else
                kept{end + 1} = row;
            end
        end
    end

    methods
        function useLevels(testCase, motor, battery, ohmicResistance)
            % A copy of config/vehicle and config/power with these levels: motor with its ESC, battery, cell resistance.
            esc = "governor";
            if motor == "gzLag", esc = "passThrough"; end
            copy = string(testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture).Folder);
            root = fileparts(fileparts(mfilename("fullpath")));
            copyfile(fullfile(root, "config", "vehicle"), copy);
            copyfile(fullfile(root, "config", "power"), copy);
            for change = ["rotor_params.m", "propulsion.MotorModel.gzLag", "propulsion.MotorModel." + motor; ...
                    "rotor_params.m", "propulsion.EscModel.passThrough", "propulsion.EscModel." + esc; ...
                    "battery_params.m", "power.BatteryModel.idealSource", "power.BatteryModel." + battery; ...
                    "battery_params.m", """ohmic_resistance_cell_ohm"", 3.0e-3", """ohmic_resistance_cell_ohm"", " + ohmicResistance]'
                file = fullfile(copy, change(1));
                text = string(fileread(file));
                testCase.assertEqual(count(text, change(2)), 1, change(1));
                writelines(replace(text, change(2), change(3)), file);
            end
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(copy));
            testCase.addTeardown(@() clear("rotor_params", "battery_params", "power_params"));
            clear("rotor_params", "battery_params", "power_params");
        end
    end

    methods (Test)
        function currentAndVoltageStartInBalance(testCase)
            % Hover on a full pack: 17.9 A and 16.12 V (docs/PLANT_ARCHITECTURE.md 10.4, written before the wiring).
            testCase.useLevels("dcMotor", "rint", "3.0e-3");
            cfg = case_config(loopBatteryTest.scenarioCase("trim_hover"));
            [p, ic] = models.loopSetup(cfg);
            testCase.verifyEqual(ic.battery_current_total_a, 17.9, "RelTol", 0.01);
            bus = power.batteryStep(ic.battery_current_total_a, ic.battery, p.battery_params, p.dt0);
            testCase.verifyEqual(bus.bus_voltage_v, 16.12, "AbsTol", 0.01);
            [~, telemetry] = propulsion.rotorArrayStep(ic.actuator_outputs.output, ic.rotor, ...
                plant.rotorEnvironment(ic.x0, zeros(3, 1), plant.airDensity(ic.x0, p.environment), p.contact.ground_z_ned_m), ...
                bus, p.rotor, p.propulsion, p.dt0);
            testCase.verifyEqual(sum(telemetry.battery_current_a(1:4)), ic.battery_current_total_a, "RelTol", 1e-11);
            testCase.verifyEqual(ic.rotor_telemetry.battery_current_a, telemetry.battery_current_a, "RelTol", 1e-11);
        end

        function fullDutyStartFindsItsCurrent(testCase)
            % 1 % charge and full thrust: the duty is at its limit, so I = 4 (V - K_e 1000) / R_m and V = V_oc - 16 mOhm I give
            % V = (V_oc + 0.64 K_e 1000) / 1.64 = 11.27 V. A plain iteration needs more than 60 steps here.
            testCase.useLevels("dcMotor", "rint", "3.0e-3");
            cfg = case_config(loopBatteryTest.scenarioCase("trim_hover"));
            cfg.thrust_sp = [0; 0; -1];
            cfg.initial_state_of_charge = 0.01;
            [~, ic] = models.loopSetup(cfg);
            testCase.assertEqual(ic.rotor_speed(1:4), 1000 * ones(4, 1), "RelTol", 1e-12);
            testCase.assertEqual(ic.rotor_telemetry.esc_duty(1:4), ones(4, 1));
            backEmf = 60 / (2 * pi * 920) * 1000;
            openCircuit = 4 * (-1.031 * exp(-0.35) + 3.685 + 0.2156e-2 - 0.1178e-4 + 0.3201e-6);
            voltage = (openCircuit + 0.64 * backEmf) / 1.64;
            testCase.verifyEqual(ic.battery_current_total_a, 40 * (voltage - backEmf), "RelTol", 1e-10);
        end

        function batteryReadsTheCurrentOfThePreviousStep(testCase, level)
            % 0.1 s, starting a climb: V_bus = 4 V_oc(S) - 16 mOhm i_pack - V_1 and S at 3600 * 5 A s, with i_pack the rotor current
            % one step earlier. V_1 follows 7.2 mOhm i_pack with 30 s (level thevenin), so it is 0.4 mV after 0.1 s.
            testCase.useLevels("dcMotor", level, "3.0e-3");
            cfg = case_config(loopBatteryTest.scenarioCase("trim_hover"));
            cfg.duration_s = 0.1;
            cfg.initial_state_of_charge = 0.75;
            cfg.position_control = true;
            cfg.position_sp = cfg.initial_state(1:3) - [0; 0; 1];
            [p, ic] = models.loopSetup(cfg);
            schedule = models.firstFlightSchedule();
            for change = ["battery", "power.batteryStep", "loopBatteryTest.recordedStep"; ...
                    "battery_current_sum", "propulsion.batteryCurrentSum", "loopBatteryTest.recordedSum"]'
                row = [schedule.block] == change(1);
                schedule(row).call = replace(schedule(row).call, change(2), change(3));
            end
            loopBatteryTest.record();
            run_loop(cfg, schedule);
            rows = loopBatteryTest.record();
            testCase.assertNumElements(rows, 2 * 400, "each block once per 0.25 ms, the battery first");
            battery = vertcat(rows{1:2:end});
            total = vertcat(rows{2:2:end});
            testCase.verifyEqual(battery(:, 1), [ic.battery_current_total_a; total(1:end - 1)], "one step late");
            testCase.verifyGreaterThan(max(total) - min(total), 0.1, "the current changes");
            charge = 0.75 - [0; cumsum(battery(1:end - 1, 1))] * 0.00025 / 18000;
            testCase.verifyEqual(battery(:, 3), charge, "AbsTol", 1e-12);
            voltage = 4 * interp1(p.battery_params.ocv_soc_breakpoints, p.battery_params.ocv_cell_v, charge) - 0.016 * battery(:, 1);
            polarization = zeros(size(voltage));
            if level == "thevenin"
                for k = 2:numel(voltage)
                    polarization(k) = polarization(k - 1) * exp(-0.00025 / 30) + 0.0072 * battery(k - 1, 1) * (1 - exp(-0.00025 / 30));
                end
                testCase.verifyGreaterThan(polarization(end), 1e-4, "it shows above the tolerance");
            end
            testCase.verifyEqual(battery(:, 2), voltage - polarization, "AbsTol", 1e-9);
        end

        function withoutMotorModelNoCurrentFlows(testCase)
            % Motor gzLag draws nothing: the flight is that of idealSource, whatever the pack resistance.
            cfg = case_config(loopBatteryTest.scenarioCase("trim_hover"));
            cfg.duration_s = 0.1;
            expected = run_loop(cfg);
            testCase.useLevels("gzLag", "thevenin", "9.0e-3");
            [~, ic] = models.loopSetup(cfg);
            testCase.verifyEqual(ic.battery_current_total_a, 0);
            testCase.verifyEqual(run_loop(cfg), expected);
        end

        function setupRejectsAnOscillatingPack(testCase)
            % 4 * 6 mOhm + 4 mOhm = 28 mOhm: gain 1.12 with four rotors of 0.10 ohm.
            testCase.useLevels("dcMotor", "rint", "6.0e-3");
            testCase.verifyError(@() models.loopSetup(case_config(loopBatteryTest.scenarioCase("trim_hover"))), "power:feedbackGain");
        end

        function initialChargeIsChecked(testCase)
            cfg = case_config(loopBatteryTest.scenarioCase("trim_hover"));
            [~, ic] = models.loopSetup(cfg);
            testCase.verifyEqual(ic.battery.state_of_charge, 1);
            cfg.initial_state_of_charge = 0.3;
            [~, ic] = models.loopSetup(cfg);
            testCase.verifyEqual(ic.battery.state_of_charge, 0.3);
            for bad = {-0.1, 1.1, NaN, "1", [0.5 0.5]}
                cfg.initial_state_of_charge = bad{1};
                testCase.verifyError(@() models.loopSetup(cfg), "loop:config");
            end
        end

        function firstFlightKeepsItsLimitsOnALowPack(testCase)
            % The whole first flight from 30 % charge with motor, ESC and battery at L1: limits of docs/requirements.csv, unchanged.
            testCase.useLevels("dcMotor", "rint", "3.0e-3");
            c = loopBatteryTest.scenarioCase("first_flight");
            cfg = case_config(c);
            cfg.initial_state_of_charge = 0.3;
            metrics = eval.caseMetrics(c, cfg, run_loop(cfg), ground_contact_params().ground_contact_params, ...
                motor_params().motor_params);
            root = fileparts(fileparts(mfilename("fullpath")));
            limits = readtable(fullfile(root, "docs", "requirements.csv"), "TextType", "string", "Delimiter", ",");
            limits = limits(limits.metric ~= "run_time_s", :);   % of the model only
            rows = check_limits(c, metrics, limits);
            testCase.assertNotEmpty(rows);
            for k = 1:height(rows)
                testCase.verifyTrue(rows.pass(k), sprintf("%s %s: %g, limit %g", rows.id(k), rows.metric(k), rows.value(k), rows.limit(k)));
            end
        end
    end
end
