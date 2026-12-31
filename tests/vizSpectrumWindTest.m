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
            % 10 Hz of amplitude 2 from 20 s to 30 s only: the peak is at 10 Hz inside those seconds, and the density integrates to the
            % mean square A^2 / 2 = 2 of the window (Parseval, one-sided, DC and Nyquist counted once).
            h = 0.002; t = (0:h:60 - h).'; y = 2 * sin(2 * pi * 10 * t) .* (t >= 20 & t < 30);
            [centre, hz, level] = viz.timeFrequency(t, [y, zeros(size(y))]);
            [~, row] = max(level(:, :, 1), [], 1);
            on = centre > 21 & centre < 29; off = centre < 18 | centre > 32;
            testCase.verifyEqual(hz(row(on)), repmat(10, nnz(on), 1), "AbsTol", 1.01 * (hz(2) - hz(1)));
            testCase.verifyLessThan(max(level(:, off, 1), [], "all"), max(level(:, on, 1), [], "all") - 100, "no tone, no power");
            testCase.verifyEqual(level(:, :, 2), repmat(-300, size(level, 1), size(level, 2)), "silence is the floor");
            testCase.verifyEqual(hz(end), 0.5 / h, "AbsTol", 1e-9, "up to half the sample rate");
            testCase.verifyEqual(centre(1), t(1) + 255 * h / 2, "AbsTol", 1e-9, "the middle of the first window of 256 samples");
            slice = find(on, 1); density = 10 .^ (level(:, slice, 1) / 10);
            testCase.verifyEqual(sum(density) * (hz(2) - hz(1)), 2, "RelTol", 0.01);
            % A signal at the Nyquist frequency, mean square 1: all power in the last bin, which counts once.
            alternate = repmat([1; -1], 600, 1); [~, hzEdge, edge] = viz.timeFrequency((0:1199).' * h, alternate);
            testCase.verifyEqual(sum(10 .^ (edge(:, 1) / 10)) * (hzEdge(2) - hzEdge(1)), 1, "RelTol", 0.01);
        end

        function aShortLogGivesNothingAndNaNStaysNaN(testCase)
            [centre, hz, level] = viz.timeFrequency((0:0.01:0.1).', zeros(11, 1));
            testCase.verifyEmpty(centre); testCase.verifyEmpty(hz); testCase.verifyEmpty(level);
            testCase.verifyError(@() viz.timeFrequency((0:9).', zeros(5, 1)), "viz:timeFrequency");
            t = (0:0.01:5).'; y = sin(t); y(100) = NaN;
            [~, ~, level] = viz.timeFrequency(t, y);
            testCase.verifyTrue(any(isnan(level), "all"), "a gap is not turned into silence");
        end

        function theWindIsTheOneThatMadeTheLog(testCase)
            % The air velocity comes from plant.rotorEnvironment itself, so the sign and the frames are the plant's: a body that turns about
            % all three axes, a wind with a vertical part, three topics at three rates (250, 100, 50 Hz). The only error is the straight line
            % between two attitude samples of 0.02 s at 0.5 rad/s: below 0.05 m/s at 3 m/s of air velocity (the cause of the tolerance).
            tEnv = (0:0.004:10).'; tPos = (0:0.01:10).'; tAtt = (0:0.02:10).'; wind = [3; -2; 0.5];
            velocity = @(t) [2 * sin(t), 1 + 0 * t, cos(t)];
            attitude = @(t) cell2mat(arrayfun(@(u) frames.quatFromRotationVector([0.4 * sin(u); 0.3 * cos(2 * u); 0.3 * u]).', t, "UniformOutput", false));
            qEnv = attitude(tEnv); vEnv = velocity(tEnv); air = zeros(numel(tEnv), 3);
            for k = 1:numel(tEnv)
                env = plant.rotorEnvironment([0; 0; 0; vEnv(k, :).'; qEnv(k, :).'; 0; 0; 0], wind, 1.225, 0);
                air(k, :) = env.air_velocity_frd_m_s.';
            end
            v = velocity(tPos);
            log.signals.rotor_environment = timetable(seconds(tEnv), air, VariableNames = "air_velocity_frd_m_s");
            log.signals.vehicle_local_position = timetable(seconds(tPos), v(:, 1), v(:, 2), v(:, 3), VariableNames = ["vx", "vy", "vz"]);
            log.signals.vehicle_attitude = timetable(seconds(tAtt), attitude(tAtt), VariableNames = "q");
            [tw, w] = viz.windAtVehicle(log);
            testCase.verifyEqual(w, repmat(wind.', numel(tw), 1), "AbsTol", 0.05);
            testCase.verifyEqual(tw([1 end]), [0; 10], "AbsTol", 1e-9);
            [tNone, wNone] = viz.windAtVehicle(struct("signals", struct()));
            testCase.verifyEmpty(tNone); testCase.verifyEmpty(wNone);
            short = log; short.signals.vehicle_attitude = short.signals.vehicle_attitude(1, :);
            testCase.verifyEmpty(viz.windAtVehicle(short));
            late = log; late.signals.rotor_environment = late.signals.rotor_environment(tEnv > 4, :);
            tLate = viz.windAtVehicle(late);
            testCase.verifyGreaterThanOrEqual(min(tLate), 4, "nothing is extrapolated before the air velocity starts");
        end

        function theSpectrogramsAndFFTsFollowFlightReview(testCase)
            % One chart for each of acceleration, angular velocity and angular acceleration, the axes added, time across, Hz up, viridis, the scale
            % from the weakest to the strongest cell; FFTs with Hz across, amplitude up, both linear, the three axes in one chart.
            cfg = runLoopGoldenTest.firstFlight();
            log = sharedFlight.model(cfg); p = models.firstFlightSetup(cfg);
            gains = struct("IMU_GYRO_CUTOFF", 40, "IMU_DGYRO_CUTOFF", 20);
            f = viz.flightAnalysis(log, p, Visible = false, Gains = gains, ControlBand = [2 12]);
            testCase.addTeardown(@() delete(f));
            tab = findall(f, "Type", "uitab", "Title", "Spectrograms");
            spectra = findall(tab, "Type", "image");
            testCase.verifyNumElements(spectra, 3, "acceleration, angular velocity, angular acceleration");
            for k = 1:numel(spectra)
                owner = ancestor(spectra(k), "axes"); cells = spectra(k).CData(spectra(k).CData > -299);
                testCase.verifyEqual(owner.CLim, [min(cells, [], "all"), max(cells, [], "all")], "AbsTol", 1e-9, "from the weakest to the strongest cell");
                testCase.verifyEqual(owner.YLim(1), 0); testCase.verifyEqual(owner.YDir, 'normal', "frequency grows upwards");
                map = colormap(owner);
                testCase.verifyEqual(map([1 end], :), [0.267 0.004 0.329; 0.992 0.906 0.145], "AbsTol", 0.01, "viridis");
            end
            testCase.verifyNumElements(findall(tab, "Type", "constantline", "Label", "IMU_GYRO_CUTOFF 40 Hz"), 3);
            testCase.verifyNumElements(findall(tab, "Type", "constantline", "Label", "IMU_DGYRO_CUTOFF 20 Hz"), 3);
            regions = findall(tab, "Type", "constantregion");
            testCase.verifyNumElements(regions, 2, "the band that the caller gave: on the two rate signals, not on the acceleration");
            for region = regions', testCase.verifyEqual(region.Value, [2 12]); end
            words = "";
            for h = findall(tab, "Type", "tiledlayout")', words = words + string(h.Subtitle.String); end
            testCase.verifySubstring(words, "no sensor noise or vibration");
            % FFT charts: Hz across, linear, three lines, the cutoffs as vertical lines.
            vib = findall(f, "Type", "uitab", "Title", "Vibration and spectra");
            for name = ["Actuator controls FFT", "Angular velocity FFT", "Angular acceleration FFT"]
                a = ancestor(findall(vib, "Type", "text", "String", name), "axes");
                testCase.verifyEqual({a.XScale, a.YScale}, {'linear', 'linear'}, name);
                testCase.verifyNumElements(findobj(a, "Type", "line"), 3, name);
                testCase.verifyEqual(sort([findall(a, "Type", "constantline", "InterceptAxis", "x").Value]), [20 40], name);
                testCase.verifyNotEmpty(findall(a, "Type", "constantline", "InterceptAxis", "y", "Label", "mean above 40 Hz"), name);
                testCase.verifyEqual(a.XLim(1), 0); testCase.verifyEqual(a.YLim(1), 0);
            end
            axesOfWind = findall(findall(f, "Type", "uitab", "Title", "Wind"), "Type", "axes");
            testCase.verifyNumElements(axesOfWind, 5, "wind north, east, down, the horizontal speed and the spectrum of the deviation");
        end

        function theControlBandIsTheCrossoverOfTheRateLoop(testCase)
            % With the whole gain set of the flight, every chart gets a band from 0 to the crossover of its axis, with the phase margin.
            cfg = runLoopGoldenTest.firstFlight();
            log = sharedFlight.model(cfg); [p, ~, ~, k] = models.firstFlightSetup(cfg);
            m = eval.rateLoopMargins(p, k.gains);
            f = viz.flightAnalysis(log, p, Visible = false, Gains = k.gains);
            testCase.addTeardown(@() delete(f));
            tab = findall(f, "Type", "uitab", "Title", "Spectrograms");
            regions = findall(tab, "Type", "constantregion");
            testCase.verifyNumElements(regions, 2, "the two rate signals");
            for region = regions', testCase.verifyEqual(region.Value, [0, max(m.crossover_hz)], "AbsTol", 1e-12); end
            words = strjoin(string(get(findall(tab, "Type", "text"), "String")));
            testCase.verifySubstring(words, sprintf("roll %.1f Hz (margin %.0f deg)", m.crossover_hz(1), m.phase_margin_deg(1)));
            testCase.verifyEqual(contains(words, "(approximate)"), ~m.exact);
        end

        function withoutGainsOrBandNothingIsGuessed(testCase)
            cfg = runLoopGoldenTest.firstFlight();
            log = sharedFlight.model(cfg); p = models.firstFlightSetup(cfg);
            f = viz.flightAnalysis(log, p, Visible = false);
            testCase.addTeardown(@() delete(f));
            tab = findall(f, "Type", "uitab", "Title", "Spectrograms");
            testCase.verifyEmpty(findall(tab, "Type", "constantline", "InterceptAxis", "y"));
            testCase.verifyEmpty(findall(tab, "Type", "constantregion"));
            for bad = {struct("IMU_GYRO_CUTOFF", 0, "IMU_DGYRO_CUTOFF", -1), struct("IMU_GYRO_CUTOFF", NaN)}
                g = viz.flightAnalysis(log, p, Visible = false, Gains = bad{1}, ControlBand = [12 2]);
                testCase.addTeardown(@() delete(g));
                tab = findall(g, "Type", "uitab", "Title", "Spectrograms");
                testCase.verifyEmpty(findall(tab, "Type", "constantline", "InterceptAxis", "y"), "a cutoff of 0 or below switches the filter off");
                testCase.verifyEmpty(findall(tab, "Type", "constantregion"), "a band that runs backwards is not drawn");
                vib = findall(g, "Type", "uitab", "Title", "Vibration and spectra");
                testCase.verifyEmpty(findall(vib, "Type", "constantline", "InterceptAxis", "x"));
            end
        end
    end
end
