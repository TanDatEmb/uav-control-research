classdef propulsionEscStatusTest < matlab.unittest.TestCase
    % ESC telemetry (issue #343): propulsion.escStatusStep reports RotorTelemetry and the bus voltage as the PX4 topic
    % esc_status, sampled every period and published after the delay.

    properties (Constant)
        Dt = 0.00025;   % s, ADR-0001 D6
    end

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            for folder = ["src", "tests", "icd", "config/vehicle"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
        end
    end

    methods (Test)
        function defaultParametersAreTheOnesOfTheIssue(testCase)
            p = esc_status_params().esc_status_params;
            testCase.verifyEqual(p.level.esc_status, propulsion.EscStatusModel.can);
            testCase.verifyEqual([p.esc_status_period_s, p.esc_status_delay_s], [0.02, 0.002]);
        end

        function handCaseInPx4Units(testCase)
            % 100 pi rad/s = 3000 rpm; 1 rad/s = 9.549 rpm, rounded to 10.
            telemetry = testCase.telemetry([100 * pi; 1; 0; 800], [1.5; -0.25; 0; 12], [25; 25.4; 25.6; -3.5]);
            [~, s] = testCase.stepAt(0, telemetry, 14.8, testCase.start(0.02, 0), testCase.params(0.02, 0));
            esc = s.esc_status.esc;
            testCase.verifyEqual([esc(1:4).esc_rpm], int32([3000, 10, 0, 7639]));
            testCase.verifyEqual([esc(1:4).esc_current], [1.5, -0.25, 0, 12]);
            testCase.verifyEqual([esc(1:4).esc_voltage], [14.8, 14.8, 14.8, 14.8]);
            testCase.verifyEqual([esc(1:4).motor_temperature], int16([25, 25, 26, -4]));
            testCase.verifyTrue(all(isnan([esc(1:4).esc_temperature])), "no ESC heat model: unknown is NaN (DroneCAN esc.Status)");
            testCase.verifyEqual([esc(1:4).failures], zeros(1, 4, "uint16"));
        end

        function headerIsThatOfADroneCanEsc(testCase)
            p = testCase.params(0.02, 0.002);
            status = testCase.runSteps(9, p);
            testCase.verifyEqual(status.esc_connectiontype, uint8(4), "ESC_CONNECTION_TYPE_CAN");
            testCase.verifyEqual(status.esc_count, uint8(4));
            testCase.verifyEqual(status.esc_online_flags, uint16(15));
            testCase.verifyEqual(status.esc_armed_flags, uint16(15));
            testCase.verifyEqual(status.counter, uint16(1));
            testCase.verifyEqual([status.timestamp, status.esc(1:4).timestamp], repmat(uint64(2000), 1, 5), "time of the publication");
        end

        function unusedSlotsStayZeroAndTheirNanIsNotRead(testCase)
            status = testCase.runSteps(9, testCase.params(0.02, 0.002));
            empty = propulsion.escStatusStepInit(testCase.params(0.02, 0.002), testCase.Dt).esc_status.esc(1);
            for i = 5:12
                testCase.verifyEqual(status.esc(i), empty);
            end
        end

        function valuesEqualTheTelemetryAfterTheDelay(testCase)
            % Telemetry that differs at every step, so a wrong sample instant or a late or early publication shows.
            for timing = [0.02 0.02 0.001 0.00025; 0.002 0.02 0 0.00025]
                period = round(timing(1) / testCase.Dt); wait = round(timing(2) / testCase.Dt);
                p = testCase.params(timing(1), timing(2));
                s = testCase.start(timing(1), timing(2));
                for k = 0:400
                    [status, s] = testCase.stepAt(k, testCase.ramp(k), 10 + k / 1000, s, p);
                    published = floor((k - wait) / period);   % index of the latest publication, from 0
                    if published < 0
                        testCase.assertEqual(status.counter, uint16(0), "nothing before the first delay");
                        continue
                    end
                    sample = published * period;
                    expected = testCase.ramp(sample);
                    testCase.assertEqual([status.esc(1:4).esc_current]', expected.battery_current_a(1:4));
                    testCase.assertEqual([status.esc(1:4).esc_rpm]', int32(round(expected.rotor_speed_rad_s(1:4) * 30 / pi)));
                    testCase.assertEqual(status.esc(4).esc_voltage, 10 + sample / 1000);
                    testCase.assertEqual(status.timestamp, uint64((sample + wait) * 250));
                    testCase.assertEqual(status.counter, uint16(published + 1));
                end
            end
        end

        function counterWrapsAsUint16(testCase)
            p = testCase.params(testCase.Dt, 0);
            s = testCase.start(testCase.Dt, 0);
            s.esc_status.counter = intmax("uint16");
            status = testCase.stepAt(0, testCase.ramp(0), 14.8, s, p);
            testCase.verifyEqual(status.counter, uint16(0));
        end

        function levelNoneReportsNothing(testCase)
            p = testCase.params(0.02, 0);
            p.level.esc_status = propulsion.EscStatusModel.none;
            s = propulsion.escStatusStepInit(p, testCase.Dt);
            first = s;
            for k = 0:100
                [status, s] = testCase.stepAt(k, testCase.ramp(k), 14.8, s, p);
            end
            testCase.verifyEqual(status, first.esc_status);
            testCase.verifyEqual(s, first);
            testCase.verifyEqual(status.esc_online_flags, uint16(0));
        end

        function outputIsTheIcdBus(testCase)
            status = testCase.runSteps(9, testCase.params(0.02, 0.002));
            expected = px4test.busStruct("EscStatus");
            testCase.verifyShape(status, expected, "EscStatus");
            testCase.verifyShape(status.esc(1), expected.esc(1), "EscReport");
        end

        function badInputsAreRejected(testCase)
            good = testCase.params(0.02, 0.002);
            for bad = {testCase.params(0.0201, 0.002), testCase.params(0, 0), testCase.params(0.02, 0.0001), ...
                    testCase.params(0.02, 0.021), testCase.params(0.02, -0.002), testCase.params(NaN, 0), testCase.params(Inf, 0)}
                testCase.verifyError(@() propulsion.escStatusStepInit(bad{1}, testCase.Dt), "propulsion:params");
            end
            testCase.verifyError(@() propulsion.escStatusStepInit(good, 0), "propulsion:input");
            s = testCase.start(0.02, 0.002);
            broken = testCase.ramp(0);
            broken.rotor_speed_rad_s(3) = NaN;
            testCase.verifyError(@() testCase.stepAt(0, broken, 14.8, s, good), "propulsion:input");
        end
    end

    methods (Access = private)
        function verifyShape(testCase, actual, expected, name)
            testCase.verifyEqual(fieldnames(actual), fieldnames(expected), name);
            for field = string(fieldnames(expected))'
                testCase.verifyClass(actual.(field), class(expected.(field)), name + "." + field);
                testCase.verifySize(actual.(field), size(expected.(field)), name + "." + field);
            end
        end

        function status = runSteps(testCase, n, p)
            s = propulsion.escStatusStepInit(p, testCase.Dt);
            for k = 0:n - 1
                [status, s] = testCase.stepAt(k, testCase.ramp(k), 14.8, s, p);
            end
        end

        function [status, s] = stepAt(testCase, k, telemetry, voltage, s, p)
            [status, s] = propulsion.escStatusStep(telemetry, struct("bus_voltage_v", voltage), k * testCase.Dt, s, ...
                rotor_params().p_rotor, p, testCase.Dt);
        end

        function s = start(testCase, period, wait)
            s = propulsion.escStatusStepInit(testCase.params(period, wait), testCase.Dt);
        end
    end

    methods (Static, Access = private)
        function p = params(period, wait)
            p = esc_status_params().esc_status_params;
            p.esc_status_period_s = period;
            p.esc_status_delay_s = wait;
        end

        function t = ramp(k)
            t = propulsionEscStatusTest.telemetry(500 + k + [0; 100; 200; 300], 0.01 * k + [1; 2; 3; 4], [25; 25; 25; 25]);
        end

        function t = telemetry(speed, current, temperature)
            slots = @(x) [x; NaN(8, 1)];
            t = propulsion.rotorTelemetry(slots(speed), slots(ones(4, 1)), slots(ones(4, 1)), slots(current), ...
                slots(zeros(4, 1)), slots(temperature), [true(4, 1); false(8, 1)]);
        end
    end
end
