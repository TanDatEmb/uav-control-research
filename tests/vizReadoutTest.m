classdef vizReadoutTest < matlab.unittest.TestCase
    % Values of the pages monitor and flight_analysis of the model: viz.flightReadout, viz.chartReadout (hand calculations),
    % and viz.flightAnalysis on a flight.

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            for folder = ["src", "tools", "tests", "config", "config/vehicle", "config/alloc", "config/ctrl", "config/estimator", ...
                    "config/profiles", "config/env", "config/power"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
        end
    end

    methods (Static)
        function h = hover(timestamp, valid)
            h = struct("timestamp", uint64(timestamp), "hover_thrust", 0.61, "valid", valid);
        end

        function v = sampleAt(view, t, roll)
            v = view; v(1) = t; v(19) = roll;
        end

        function in = sample()
            % 30 deg of roll, 2 m high, climbing, target 3 m high and 1 m north.
            in.position = struct("timestamp", uint64(5e6), "x", 0.123, "y", -0.001, "z", -2, "vx", 3, "vy", 4, "vz", -0.5);
            in.setpoint = struct("position", [1; 0; -3]);
            in.attitude = struct("q", [cosd(15); sind(15); 0; 0]);
            in.takeoff = struct("takeoff_state", uint8(5));
            in.armed = struct("armed", true);
            in.telemetry = struct("rotor_speed_rad_s", [100 * pi; 0; 10 * pi; 20 * pi; zeros(8, 1)], "battery_current_a", [1; 2; 3; 4; zeros(8, 1)]);
            in.power = struct("bus_voltage_v", 14.8);
            in.saturation = struct("actuator_saturation", int8([2; -2; 0; 0; zeros(12, 1)]));
        end

        function [r, view] = readout(in)
            [r, view] = viz.flightReadout(in.position, in.setpoint, in.attitude, in.takeoff, in.armed, in.telemetry, in.power, 0.5, in.saturation);
        end
    end

    methods (Test)
        function monitorValues(testCase)
            [r, view] = vizReadoutTest.readout(vizReadoutTest.sample());
            expected = struct("north_m", 0.12, "target_north_m", 1, "east_m", 0, "target_east_m", 0, "height_m", 2, "target_height_m", 3, ...
                "climb_m_s", 0.5, "ground_speed_m_s", 5, "roll_deg", 30, "pitch_deg", 0, "yaw_deg", 0, "motor_1_rpm", 3000, ...
                "motor_2_rpm", 0, "motor_3_rpm", 300, "motor_4_rpm", 600, "voltage_v", 14.8, "current_a", 10, "charge_percent", 50, ...
                "armed", 1, "phase", 5, "motor_1_limit", 2, "motor_2_limit", -2, "motor_3_limit", 0, "motor_4_limit", 0);
            testCase.verifyEqual(r, expected, "AbsTol", 1e-9);
            testCase.verifySize(view, [21 1]);
            testCase.verifyEqual(view(1:4), [5; 0.123; -0.001; -2], "AbsTol", 1e-12);
            testCase.verifyEqual(view(19:21), [30; 0; 0], "AbsTol", 1e-9);
        end

        function noTargetStaysEmpty(testCase)
            in = vizReadoutTest.sample();
            in.setpoint.position = nan(3, 1);
            in.telemetry.battery_current_a(:) = NaN;
            [r, view] = vizReadoutTest.readout(in);
            testCase.verifyEqual([r.target_north_m, r.target_east_m, r.target_height_m], nan(1, 3), "no target, no number");
            testCase.verifyEqual(view(9:11), view(2:4), "the 3D view marks the vehicle itself");
            testCase.verifyEqual(r.current_a, 0);
        end

        function chartValues(testCase)
            in = vizReadoutTest.sample();
            c = viz.chartReadout(in.position, in.setpoint, in.attitude, struct("q_d", [cosd(5); 0; sind(5); 0]), struct("xyz", [pi; 0; -pi / 2]), ...
                [pi / 2; 0; NaN], [1; 2; -3], [0; 0; -0.6], [0.1; 0.2; 0.3], false, struct("xyz", [1; 2; -9.8]), in.telemetry, struct("output", [200 * pi; 0; 20 * pi; 40 * pi; zeros(12, 1)]), vizReadoutTest.hover(0, false), 0.5);
            testCase.verifyEqual([c.up_m, c.up_sp_m, c.v_up_m_s, c.v_up_sp_m_s], [2 3 0.5 3], "up is positive");
            testCase.verifyEqual([c.roll_deg, c.pitch_sp_deg], [30 10], "AbsTol", 1e-9);
            testCase.verifyEqual([c.p_deg_s, c.p_sp_deg_s, c.r_deg_s, c.r_sp_deg_s], [180 90 -90 NaN], "AbsTol", 1e-9);
            testCase.verifyEqual([c.motor_1_krpm, c.motor_2_krpm, c.motor_3_krpm, c.motor_4_krpm], [3 0 0.3 0.6], "AbsTol", 1e-12);
            testCase.verifyEqual([c.motor_1_sp_krpm, c.motor_2_sp_krpm, c.motor_3_sp_krpm, c.motor_4_sp_krpm], [6 0 0.6 1.2], "AbsTol", 1e-12);
            testCase.verifyEqual([c.torque_roll, c.torque_pitch, c.torque_yaw, c.thrust, c.accel_z_m_s2, c.saturated], [0.1 0.2 0.3 0.6 -9.8 1]);
        end

        function theHoverThrustChangesItsLineWhenItIsValid(testCase)
            % Nothing published, learning, valid: the set value stays, the estimate is on one line at a time.
            in = vizReadoutTest.sample();
            for c = {0, false, [0.5 NaN NaN]; 20000, false, [0.5 0.61 NaN]; 40000, true, [0.5 NaN 0.61]}'
                r = viz.chartReadout(in.position, in.setpoint, in.attitude, struct("q_d", [1; 0; 0; 0]), struct("xyz", zeros(3, 1)), ...
                    zeros(3, 1), zeros(3, 1), zeros(3, 1), zeros(3, 1), true, struct("xyz", zeros(3, 1)), in.telemetry, ...
                    struct("output", zeros(16, 1)), vizReadoutTest.hover(c{1}, c{2}), 0.5);
                testCase.verifyEqual([r.hover_thrust_sp, r.hover_thrust_learning, r.hover_thrust_valid], c{3});
            end
        end

        function anInactiveAttitudeSetpointStaysEmpty(testCase)
            in = vizReadoutTest.sample();
            c = viz.chartReadout(in.position, in.setpoint, in.attitude, struct("q_d", nan(4, 1)), struct("xyz", zeros(3, 1)), ...
                zeros(3, 1), zeros(3, 1), zeros(3, 1), zeros(3, 1), true, struct("xyz", zeros(3, 1)), in.telemetry, struct("output", [200 * pi; 0; 20 * pi; 40 * pi; zeros(12, 1)]), vizReadoutTest.hover(0, false), 0.5);
            testCase.verifyEqual([c.roll_sp_deg, c.pitch_sp_deg, c.yaw_sp_deg], nan(1, 3));
            testCase.verifyEqual(c.roll_deg, 30, "AbsTol", 1e-9);
        end

        function theHorizonTurnsLikeTheRealOne(testCase)
            % Right roll: the right end of the horizon goes up. Nose up: the horizon goes down.
            fig = viz.liveView("open", [], [0.1 -0.1 0.1 -0.1; 0.1 -0.1 -0.1 0.1; 0 0 0 0], [1 1 -1 -1], 10000);
            testCase.addTeardown(@() delete(fig));
            [~, view] = vizReadoutTest.readout(vizReadoutTest.sample());   % 30 deg of right roll
            viz.liveView("draw", view);
            earth = findall(fig, "Type", "patch", "FaceColor", [0.80 0.72 0.62]);
            ends = reshape([earth.XData([1 end]), earth.YData([1 end])], 1, []);   % the ground is drawn from the left end of the horizon to the right end
            testCase.verifyEqual(ends, [-cosd(30), cosd(30), -sind(30), sind(30)], "AbsTol", 1e-6);
            in = vizReadoutTest.sample();
            in.attitude.q = [cosd(5); 0; sind(5); 0];   % 10 deg nose up
            in.setpoint.position = [8; 0; -6];
            [~, view] = vizReadoutTest.readout(in);
            viz.liveView("draw", view);
            testCase.verifyEqual(reshape(earth.YData([1 end]), 1, []), [-10 -10] / 45, "AbsTol", 1e-6);
            scene = ancestor(findall(fig, "Type", "hgtransform"), "axes");
            testCase.verifyGreaterThan(scene.XLim(2), 8, "a far target stays in the picture");
            testCase.verifyLessThan(scene.ZLim(1), -6);
        end

        function aPacedRunDrawsOnlyWhatItCanAfford(testCase)
            % After "start" a sample is skipped when the run is behind real time or the last drawing is under 1/30 s back;
            % "finish" shows the last one. Without "start" every sample is drawn (#249).
            fig = viz.liveView("open", [], [0.1 -0.1 0.1 -0.1; 0.1 -0.1 -0.1 0.1; 0 0 0 0], [1 1 -1 -1], 10000);
            testCase.addTeardown(@() delete(fig));
            [~, view] = vizReadoutTest.readout(vizReadoutTest.sample());
            earth = findall(fig, "Type", "patch", "FaceColor", [0.80 0.72 0.62]);
            shown = @() asind(earth.YData(end));
            at = @(t, roll) vizReadoutTest.sampleAt(view, t, roll);
            viz.liveView("draw", at(0, 10)); viz.liveView("draw", at(0.001, 20));
            testCase.verifyEqual(shown(), 20, "AbsTol", 1e-6, "no start: every sample is drawn");
            viz.liveView("start");
            viz.liveView("draw", at(0, 10));
            testCase.verifyEqual(shown(), 10, "AbsTol", 1e-6, "the first sample of a run is drawn");
            viz.liveView("draw", at(0.01, 20));
            testCase.verifyEqual(shown(), 10, "AbsTol", 1e-6, "under 1/30 s of simulated time after the last drawing");
            pause(0.3);
            viz.liveView("draw", at(0.05, 30));
            testCase.verifyEqual(shown(), 10, "AbsTol", 1e-6, "behind real time by 0.25 s: skipped");
            viz.liveView("finish");
            testCase.verifyEqual(shown(), 30, "AbsTol", 1e-6, "the last sample is shown at the end");
            viz.liveView("draw", at(0.1, 5));
            testCase.verifyEqual(shown(), 5, "AbsTol", 1e-6, "finish ends the throttle");
        end

        function theTrailHasTenMinutes(testCase)
            % An endless flight must not make the view slower and slower (#316).
            fig = viz.liveView("open", [], [0.1 -0.1 0.1 -0.1; 0.1 -0.1 -0.1 0.1; 0 0 0 0], [1 1 -1 -1], 10000);
            testCase.addTeardown(@() delete(fig));
            [~, view] = vizReadoutTest.readout(vizReadoutTest.sample());
            curve = @() findall(fig, "Type", "line", "LineStyle", "--");   % the target height
            for t = 0:10:600, viz.liveView("draw", vizReadoutTest.sampleAt(view, t, 0)); end
            testCase.verifyEqual(curve().XData([1 end]), [0 600], "up to 10 minutes nothing is cut");
            viz.liveView("draw", vizReadoutTest.sampleAt(view, 610, 0));
            testCase.verifyEqual(curve().XData, 70:10:610);
            testCase.verifyEqual(ancestor(curve(), "axes").XLim, [70 610]);
        end

        function analysisOfAFlight(testCase)
            cfg = runLoopGoldenTest.firstFlight();
            log = sharedFlight.model(cfg);
            p = models.firstFlightSetup(cfg);
            f = viz.flightAnalysis(log, p, Visible = false);
            testCase.addTeardown(@() delete(f));
            tabs = findall(f, "Type", "uitab");
            testCase.verifyEqual(sort(string({tabs.Title})), sort(["Position", "Attitude and control", "Motors and power", "Vibration and spectra", "Spectrograms", "Wind", "Control quality", "Step responses"]));
            for tab = tabs'
                kind = "line"; if tab.Title == "Spectrograms", kind = "image"; end
                testCase.verifyNotEmpty(findall(tab, "Type", kind), tab.Title + " has curves");
            end
        end

        function theHoverThrustChartShowsSetValueEstimateAndValid(testCase)
            % An estimate from 5 s on that goes from 0.59 to 0.62, valid from 7 s to 12 s, then one NaN message.
            cfg = runLoopGoldenTest.firstFlight();
            log = sharedFlight.model(cfg);
            t = (0:0.02:15).';
            published = t >= 5;
            hover = 0.62 - 0.03 * exp(-(t - 5));
            hover(~published) = 0;
            hover(t > 12) = NaN;
            log.signals.hover_thrust_estimate = timetable(seconds(t), uint64(1e6 * t) .* uint64(published), hover, t >= 7 & t <= 12, ...
                'VariableNames', {'timestamp', 'hover_thrust', 'valid'});
            f = viz.flightAnalysis(log, models.firstFlightSetup(cfg), Visible = false, HoverThrust = 0.59);
            testCase.addTeardown(@() delete(f));
            a = ancestor(findall(f, "Type", "text", "String", "Hover thrust estimate"), "axes");
            curve = findobj(a, "Type", "line", "LineStyle", "-");
            drawn = curve.XData(isfinite(curve.YData));
            testCase.verifyEqual(drawn([1 end]), [5 12], "AbsTol", 1e-9, "nothing before the first message or after the NaN message");
            command = findobj(a, "Type", "line", "LineStyle", "--");
            [~, at] = min(abs(command.XData - 12));   % hover before the step to the north
            testCase.verifyEqual(command.YData(at), 0.596, "AbsTol", 0.01, "the thrust command, up is positive");
            level = findall(a, "Type", "constantline", "Label", "MPC_THR_HOVER");
            valid = findall(a, "Type", "constantline", "Label", "valid");
            testCase.verifyEqual({level.InterceptAxis, level.Value}, {'y', 0.59});
            testCase.verifyEqual({valid.InterceptAxis, valid.Value}, {'x', 7}, "AbsTol", 1e-9);
            testCase.verifyLessThan(diff(a.YLim), 0.2, "the scale follows the estimate, not the thrust command");
            testCase.verifyTrue(a.YLim(1) < 0.59 && a.YLim(2) > 0.62);
        end

        function theHoverThrustChartWithoutAnEstimateSaysWhy(testCase)
            % A log without the topic, and one of a flight that never published; both without a set value.
            cfg = runLoopGoldenTest.firstFlight();
            log = sharedFlight.model(cfg);
            silent = log;
            silent.signals.hover_thrust_estimate = timetable(seconds([0; 45]), zeros(2, 1, "uint64"), [0; 0], [false; false], ...
                'VariableNames', {'timestamp', 'hover_thrust', 'valid'});
            if isfield(log.signals, "hover_thrust_estimate")
                log.signals = rmfield(log.signals, "hover_thrust_estimate");
            end
            logs = {log, silent};
            says = ["not in this log", "no estimate in this flight"];
            for k = 1:2
                f = viz.flightAnalysis(logs{k}, models.firstFlightSetup(cfg), Visible = false);
                testCase.addTeardown(@() delete(f));
                a = ancestor(findall(f, "Type", "text", "String", "Hover thrust estimate"), "axes");
                testCase.verifyNumElements(findobj(a, "Type", "text", "String", says(k)), 1);
                testCase.verifyEmpty(findall(a, "Type", "constantline"));
            end
        end

        function theGreatestAnglesCountEverySample(testCase)
            % The curves keep one sample of several; a peak of one sample between them is in the numbers (issue #322).
            cfg = runLoopGoldenTest.firstFlight();
            log = sharedFlight.model(cfg);
            q = log.signals.vehicle_attitude.q;
            q(2, :) = [cosd(20) * cosd(-15), sind(20) * cosd(-15), cosd(20) * sind(-15), -sind(20) * sind(-15)];   % roll 40, pitch -30 deg
            log.signals.vehicle_attitude.q = q;
            panels = viz.plotData(log);
            curves = panels(1).series;
            testCase.assertLessThan([max(abs(curves(1).y)), max(abs(curves(3).y))], [40 30] - 1, "the curves miss the peaks");
            f = viz.flightAnalysis(log, models.firstFlightSetup(cfg), Visible = false);
            testCase.addTeardown(@() delete(f));
            testCase.verifySubstring(strjoin(cellfun(@(t) strjoin(string(t)), get(findall(f, "Type", "text"), "String"))), "40.0 and 30.0 deg");
        end
    end
end
