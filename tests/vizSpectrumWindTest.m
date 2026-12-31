classdef vizSpectrumWindTest < matlab.unittest.TestCase
    % viz.timeFrequency on signals of known content, viz.windAtVehicle against the wind that made the log, and the two new tabs of
    % viz.flightAnalysis (issue #408).

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            for folder = ["src", "config", "tests"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder), IncludeSubfolders = true));
            end
        end
    end

    methods (Test)
        function aToneShowsAtItsFrequencyAndItsTime(testCase)
            % 10 Hz of amplitude 2 from 20 s to 30 s only: the peak is at 10 Hz, inside those seconds, and 4 = A^2 / 2 * 2 sets its power.
            h = 0.002; t = (0:h:60 - h).'; y = 2 * sin(2 * pi * 10 * t) .* (t >= 20 & t < 30) + 0 * t;
            [centre, hz, level] = viz.timeFrequency(t, [y, zeros(size(y))]);
            [~, row] = max(level(:, :, 1), [], 1);
            on = centre > 21 & centre < 29; off = centre < 18 | centre > 32;
            testCase.verifyEqual(hz(row(on)), repmat(10, 1, nnz(on)).', "AbsTol", 1.01 * (hz(2) - hz(1)));
            testCase.verifyLessThan(max(level(:, off, 1), [], "all"), max(level(:, on, 1), [], "all") - 100, "no tone, no power");
            testCase.verifyEqual(hz(end), 0.5 / h, "AbsTol", 1e-9, "up to half the sample rate");
            % Integral of the density over frequency is the mean square of the window: A^2 / 2 = 2.
            slice = find(on, 1); density = 10 .^ (level(:, slice, 1) / 10);
            testCase.verifyEqual(sum(density) * (hz(2) - hz(1)), 2, "RelTol", 0.1);
        end

        function aShortLogGivesNothing(testCase)
            [centre, hz, level] = viz.timeFrequency((0:0.01:0.1).', zeros(11, 1));
            testCase.verifyEmpty(centre); testCase.verifyEmpty(hz); testCase.verifyEmpty(level);
        end

        function theWindIsTheOneThatMadeTheLog(testCase)
            % Body moving at a changing velocity, attitude turning, wind constant: wind = v - R * (R' * (v - wind)).
            t = (0:0.01:10).'; n = numel(t); wind = [3 -2 0.5];
            v = [2 * sin(t), 1 + 0 * t, cos(t)]; yaw = 0.3 * t; q = [cos(yaw / 2), 0 * t, 0 * t, sin(yaw / 2)];
            air = zeros(n, 3);
            for k = 1:n, air(k, :) = frames.rotateWorldToBody(q(k, :).', (v(k, :) - wind).').'; end
            log.signals.rotor_environment = timetable(seconds(t), air, VariableNames = "air_velocity_frd_m_s");
            log.signals.vehicle_local_position = timetable(seconds(t), v(:, 1), v(:, 2), v(:, 3), VariableNames = ["vx", "vy", "vz"]);
            log.signals.vehicle_attitude = timetable(seconds(t), q, VariableNames = "q");
            [tw, w] = viz.windAtVehicle(log);
            testCase.verifyEqual(w, repmat(wind, numel(tw), 1), "AbsTol", 1e-9);
            testCase.verifyEqual(tw([1 end]), t([1 end]));
            testCase.verifyEqual(viz.windAtVehicle(struct("signals", struct())), zeros(0, 1), "a log without the topic");
        end

        function theTwoTabsHaveTheirCharts(testCase)
            cfg = runLoopGoldenTest.firstFlight();
            log = sharedFlight.model(cfg); p = models.firstFlightSetup(cfg);
            gains = struct("IMU_GYRO_CUTOFF", 40, "IMU_DGYRO_CUTOFF", 20);
            f = viz.flightAnalysis(log, p, Visible = false, Gains = gains, ControlBand = [2 12]);
            testCase.addTeardown(@() delete(f));
            spectra = findall(findall(f, "Type", "uitab", "Title", "Spectrograms"), "Type", "image");
            testCase.verifyNumElements(spectra, 6, "body rate and torque command, three axes each");
            lines = findall(findall(f, "Type", "uitab", "Title", "Spectrograms"), "Type", "constantline", "InterceptAxis", "y");
            testCase.verifyEqual(sort([lines.Value]), [20 20 20 40 40 40], "the cutoffs of the parameters, one per chart");
            testCase.verifyNumElements(findall(findall(f, "Type", "uitab", "Title", "Spectrograms"), "Type", "constantregion"), 6, "the band that the caller gave");
            words = "";
            for h = findall(findall(f, "Type", "uitab", "Title", "Spectrograms"), "Type", "tiledlayout")', words = words + string(h.Subtitle.String); end
            testCase.verifySubstring(words, "no sensor noise or vibration");
            axesOfWind = findall(findall(f, "Type", "uitab", "Title", "Wind"), "Type", "axes");
            testCase.verifyNumElements(axesOfWind, 9, "wind, position error and angle error, three each");
        end

        function withoutGainsOrBandNothingIsGuessed(testCase)
            cfg = runLoopGoldenTest.firstFlight();
            log = sharedFlight.model(cfg); p = models.firstFlightSetup(cfg);
            f = viz.flightAnalysis(log, p, Visible = false);
            testCase.addTeardown(@() delete(f));
            tab = findall(f, "Type", "uitab", "Title", "Spectrograms");
            testCase.verifyEmpty(findall(tab, "Type", "constantline", "InterceptAxis", "y"));
            testCase.verifyEmpty(findall(tab, "Type", "constantregion"));
        end
    end
end
