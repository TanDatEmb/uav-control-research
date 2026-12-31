classdef vizTest < matlab.unittest.TestCase
    % viz.plotSet, viz.plotData and viz.replay3d (issue #101, ADR-0006 D63, D64). The unit tests run on a synthetic log
    % with the signal shapes of run_flight (timetables of the estimate, setpoint and actuator topics); the last test
    % uses a real run_flight log. Expected values are hand calculations.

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
        function log = syntheticLog(duration)
            % Roll 0.3 rad at the end of a straight climb; two rates in the log (50 Hz estimate, 500 Hz actuator).
            tSlow = (0:0.02:duration)'; tFast = (0:0.002:duration)';
            nS = numel(tSlow); nF = numel(tFast);
            rampS = tSlow / duration; rampF = tFast / duration;
            roll = 0.3 * rampS; pitch = -0.1 * rampS; yaw = 0.5 * rampS;
            q = zeros(nS, 4);
            for k = 1:nS   % q = Rz(yaw) Ry(pitch) Rx(roll)
                qz = [cos(yaw(k) / 2); 0; 0; sin(yaw(k) / 2)]; qy = [cos(pitch(k) / 2); 0; sin(pitch(k) / 2); 0];
                qx = [cos(roll(k) / 2); sin(roll(k) / 2); 0; 0];
                q(k, :) = frames.quatMultiply(qz, frames.quatMultiply(qy, qx)).';
            end
            z = -2 * rampS;
            s = struct();
            s.vehicle_attitude = vizTest.tt(tSlow, "q", q);
            s.vehicle_attitude_setpoint = vizTest.tt(tSlow, "q_d", [cos(0.1) * ones(nS, 1), zeros(nS, 2), sin(0.1) * ones(nS, 1)]);   % yaw 0.2 rad
            s.vehicle_angular_velocity = vizTest.tt(tSlow, "xyz", [0.3 * ones(nS, 1) / duration, zeros(nS, 2)]);
            s.rates_sp = vizTest.tt(tSlow, "Data", [zeros(nS, 2), 0.1 * ones(nS, 1)]);   % a plain signal, as in run_flight
            s.vehicle_local_position = vizTest.tt(tSlow, ["x", "y", "z", "vx", "vy", "vz"], ...
                [ones(nS, 1), 2 * ones(nS, 1), z, 0.5 * ones(nS, 1), zeros(nS, 1), -2 * ones(nS, 1) / duration]);
            s.trajectory_setpoint = vizTest.tt(tSlow, "position", [zeros(nS, 2), -2 * ones(nS, 1)]);
            s.vel_sp = vizTest.tt(tSlow, "Data", [0.5 * ones(nS, 1), zeros(nS, 2)]);
            s.thrust_sp = vizTest.tt(tSlow, "Data", [zeros(nS, 2), -0.6 * ones(nS, 1)]);
            s.torque_sp = vizTest.tt(tFast, "Data", 0.01 * [sin(2 * pi * rampF), zeros(nF, 2)]);
            s.actuator_outputs_prev_g0 = vizTest.tt(tFast, ["noutputs", "output"], ...
                [4 * ones(nF, 1), 500 + 100 * rampF * ones(1, 4), zeros(nF, 12)]);
            s.takeoff_status = vizTest.tt(tSlow, "takeoff_state", uint8(1 + floor(4 * min(rampS, 0.999))));
            s.torque_setpoint_achieved = vizTest.tt(tSlow, "Data", rampS < 0.8);
            log = struct("signals", s, "sim_time_s", 0);
        end

        function tt = tt(t, names, data)
            % A timetable with one variable per name (columns of data, one each unless a single name takes all).
            if isscalar(names)
                tt = timetable(seconds(t), data, 'VariableNames', cellstr(names));
            elseif strcmp(names(2), "output")   % noutputs and output
                tt = timetable(seconds(t), data(:, 1), data(:, 2:end), 'VariableNames', cellstr(names));
            else
                cols = num2cell(data, 1);
                tt = timetable(seconds(t), cols{:}, 'VariableNames', cellstr(names));
            end
        end

        function pRotor = fourRotors()
            pRotor = struct("position_frd_m", {[0.2; 0.2; 0], [-0.2; -0.2; 0], [0.2; -0.2; 0], [-0.2; 0.2; 0]}, ...
                "spin_dir", {1, 1, -1, -1});
        end

        function t = player()
            t = timerfindall("Name", "replay3d");
        end

        function fig = replayWindow()
            fig = findall(groot, "Type", "figure", "Tag", "replay3d");
        end

        function p = trail(fig)
            % The points of the longest line, n x 3.
            lines = findall(fig, "Type", "line");
            [~, k] = max(arrayfun(@(h) numel(h.XData), lines));
            xyz = get(lines(k), {"XData", "YData", "ZData"});   % one read: the timer may draw a frame between three
            p = vertcat(xyz{:}).';
        end

        function text = readout(fig)
            text = strjoin(string(get(findall(fig, "Type", "text"), "String")));
        end

        function closeReplay()
            delete(findall(groot, "Type", "figure", "Tag", "replay3d"));
            delete(vizTest.player());
        end

        function closeFigures(result)
            if isfield(result, "figure") && isvalid(result.figure), close(result.figure); end
        end
    end

    methods (Test)
        function nineAxesWithTheSetTitlesAndUnits(testCase)
            result = viz.plotSet(vizTest.syntheticLog(4));
            testCase.addTeardown(@() vizTest.closeFigures(result));
            testCase.verifyEqual(numel(result.axes), 9);
            titles = ["Attitude", "Body rates", "Position NED", "Velocity NED", "Thrust setpoint", "Torque setpoint", ...
                "Motor speeds", "Flight phase", "Saturation"];
            units = ["deg", "deg/s", "m", "m/s", "1", "1", "rad/s", "0 uninit 1 disarmed 2 spoolup 3 ready 4 rampup 5 flight", ...
                "1 torque setpoint not achieved"];
            for k = 1:9
                testCase.verifyEqual(string(result.axes(k).Title.String), titles(k));
                testCase.verifyEqual(string(result.axes(k).YLabel.String), units(k));
                testCase.verifyEqual(string(result.axes(k).XLabel.String), "time, s");
            end
        end

        function linesAreDrawnWithStylesAndColours(testCase)
            result = viz.plotSet(vizTest.syntheticLog(4));
            testCase.addTeardown(@() vizTest.closeFigures(result));
            for k = 1:9
                testCase.verifyEqual(numel(result.axes(k).Children), nnz(arrayfun(@(s) size(s.y, 2), result.panels(k).series)), ...
                    sprintf("one line per series column in panel %d", k));
            end
            lines1 = flipud(result.axes(1).Children);          % drawing order: roll, roll sp, pitch, ...
            testCase.verifyEqual(string({lines1.LineStyle}), repmat(["-", "--"], 1, 3));
            testCase.verifyEqual(lines1(1).Color, lines1(2).Color, "a setpoint has the colour of its estimate");
            testCase.verifyNotEqual(lines1(1).Color, lines1(3).Color);
            lines5 = result.axes(5).Children;                   % thrust setpoint: setpoint-only panel
            colours = vertcat(lines5.Color);
            testCase.verifyEqual(size(unique(colours, "rows"), 1), 3, "three distinct colours");
            testCase.verifyEqual(lines1(1).YData(end), result.panels(1).series(1).y(end), "the plot shows the plotted data");
        end

        function anglesAreInDegrees(testCase)
            panels = viz.plotData(vizTest.syntheticLog(4));
            roll = panels(1).series(1);
            testCase.verifyEqual(panels(1).series(1).name, "roll");
            testCase.verifyEqual(roll.y(end), rad2deg(0.3), "AbsTol", 1e-12, "0.3 rad of roll is 17.19 deg");
            rate = panels(2).series(1);
            testCase.verifyEqual(rate.y(end), rad2deg(0.3 / 4), "AbsTol", 1e-12, "body rate p in deg/s");
            testCase.verifyEqual(panels(1).series(2).kind, "setpoint");
            testCase.verifyEqual(panels(1).series(3).y(end), rad2deg(-0.1), "AbsTol", 1e-12, "pitch");
            testCase.verifyEqual(panels(1).series(5).y(end), rad2deg(0.5), "AbsTol", 1e-12, "yaw");
            testCase.verifyEqual(panels(1).series(6).y(end), rad2deg(0.2), "AbsTol", 1e-12, "yaw setpoint from q_d");
            testCase.verifyEqual(panels(2).series(6).y(end), rad2deg(0.1), "AbsTol", 1e-12, "rate setpoint r");
        end

        function otherPanelsCarryTheLoggedValues(testCase)
            panels = viz.plotData(vizTest.syntheticLog(4));
            testCase.verifyEqual(panels(3).series(1).y(end), 1, "north position");
            testCase.verifyEqual(panels(3).series(5).y(end), 0 - 2, "AbsTol", 1e-12, "down position at the end");
            testCase.verifyEqual(panels(3).series(6).y(end), -2, "down setpoint");
            testCase.verifyEqual(panels(4).series(1).y(end), 0.5, "vx");
            testCase.verifyEqual(panels(4).series(2).y(end), 0.5, "vx setpoint");
            testCase.verifyEqual(panels(5).series(3).y(1), -0.6, "thrust z setpoint");
            testCase.verifyEqual(numel(panels(7).series), 4, "noutputs rotors");
            testCase.verifyEqual(panels(7).series(1).y(end), 600, "AbsTol", 1e-9, "motor speed rad/s");
            testCase.verifyTrue(panels(8).stairs && panels(9).stairs);
            testCase.verifyEqual(panels(8).series.y(end), 4, "last phase: rampup (1 + floor(4 * 0.999))");
            testCase.verifyEqual(panels(9).series.y([1 end]), [0; 1], "saturated flag: 0 while achieved, 1 after 80 % of the run");
        end

        function discreteSignalsKeepEveryChange(testCase)
            log = vizTest.syntheticLog(100);            % 5001 samples: stride 2 would skip single-sample pulses
            n = height(log.signals.torque_setpoint_achieved);
            flag = true(n, 1); flag(1000) = false;      % a one-sample dropout on a row the stride-2 grid skips
            log.signals.torque_setpoint_achieved.Data = flag;
            sat = viz.plotData(log); sat = sat(9).series;
            testCase.verifyEqual(max(sat.y), 1, "the pulse is still in the data");
        end

        function sameLogGivesTheSamePlottedData(testCase)
            log = vizTest.syntheticLog(4);
            testCase.verifyEqual(viz.plotData(log), viz.plotData(log));
            a = viz.plotSet(log); b = viz.plotSet(log);
            testCase.addTeardown(@() vizTest.closeFigures(a));
            testCase.addTeardown(@() vizTest.closeFigures(b));
            testCase.verifyEqual(a.panels, b.panels);
        end

        function longSeriesAreDecimatedWithTheLastSampleKept(testCase)
            panels = viz.plotData(vizTest.syntheticLog(100));   % 5001 slow and 50001 fast samples
            torque = panels(6).series(1);
            testCase.verifyLessThanOrEqual(numel(torque.t_s), 4001);
            testCase.verifyEqual(torque.t_s(end), 100, "AbsTol", 1e-12, "the last sample is kept");
            testCase.verifyEqual(torque.t_s(1), 0);
            testCase.verifyEqual(numel(panels(1).series(1).t_s), 2501, "5001 samples, stride 2");
        end

        function noTruthTopicIsRead(testCase)
            log = vizTest.syntheticLog(4);
            reference = viz.plotData(log);
            log.state = NaN(10, 13);                       % run_flight truth state
            log.time_s = nan(10, 1);
            log.signals.x_k = log.signals.vehicle_attitude; log.signals.x_k.q(:) = NaN;
            log.signals.rotor_telemetry = log.signals.vehicle_attitude; log.signals.rotor_telemetry.q(:) = NaN;
            log.signals.vehicle_local_position_groundtruth = log.signals.vehicle_local_position;
            log.signals.vehicle_local_position_groundtruth.x(:) = 99;
            log.signals.plant_state = log.signals.vehicle_attitude;
            testCase.verifyEqual(viz.plotData(log), reference, "truth fields and topics change nothing");
            log.signals = rmfield(log.signals, "vehicle_local_position");
            testCase.verifyError(@() viz.plotData(log), "viz:log", "a missing estimate is not replaced by truth");
        end

        function exportsPngAndVectorPdfToAFolder(testCase)
            folder = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture).Folder;
            target = fullfile(folder, "out", "figs");
            result = viz.plotSet(vizTest.syntheticLog(4), ExportFolder = target);
            testCase.addTeardown(@() vizTest.closeFigures(result));
            png = dir(fullfile(target, "plot_set.png")); pdf = dir(fullfile(target, "plot_set.pdf"));
            testCase.verifyEqual(numel(png), 1); testCase.verifyEqual(numel(pdf), 1);
            testCase.verifyGreaterThan(png.bytes, 5e3);
            testCase.verifyGreaterThan(pdf.bytes, 1e3);
            head = fileread(fullfile(target, "plot_set.pdf"));
            testCase.verifyTrue(startsWith(head, "%PDF"), "a PDF file");
        end

        function replayWritesDurationTimesThirtyFrames(testCase)
            folder = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture).Folder;
            file = fullfile(folder, "replay.mp4");
            pRotor = struct("position_frd_m", {[0.2; 0.2; 0], [-0.2; -0.2; 0], [0.2; -0.2; 0], [-0.2; 0.2; 0]}, ...
                "spin_dir", {1, 1, -1, -1});
            [n, file] = viz.replay3d(vizTest.syntheticLog(1), pRotor, file);   % .avi where VideoWriter has no MPEG-4 (Linux)
            testCase.verifyEqual(n, 30, "1 s at 30 frames per second");
            reader = VideoReader(file);
            testCase.verifyEqual(reader.NumFrames, 30);
            testCase.verifyEqual(reader.FrameRate, 30, "AbsTol", 1e-9);
            testCase.verifyEqual(reader.Duration, 1, "AbsTol", 1e-6);
            first = read(reader, 1); last = read(reader, 30);
            testCase.verifyGreaterThan(nnz(first < 250), 500, "the first frame has drawn content, not a blank page");
            testCase.verifyGreaterThan(nnz(first ~= last), 200, "the vehicle and the readout move between frames");
        end

        function replayIgnoresTruthAndFollowsALogThatStartsLate(testCase)
            folder = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture).Folder;
            pRotor = struct("position_frd_m", {[0.2; 0.2; 0], [-0.2; -0.2; 0]}, "spin_dir", {1, -1});
            log = vizTest.syntheticLog(1);
            for name = fieldnames(log.signals).'
                log.signals.(name{1}).Time = log.signals.(name{1}).Time + seconds(10);   % a cropped log: starts at 10 s
            end
            log.state = NaN(5, 13);
            log.signals.x_k = log.signals.vehicle_attitude; log.signals.x_k.q(:) = NaN;
            [n, file] = viz.replay3d(log, pRotor, fullfile(folder, "late.mp4"));
            testCase.verifyEqual(n, 30, "the duration counts from the first logged time");
            reader = VideoReader(file);
            testCase.verifyGreaterThan(nnz(read(reader, 1) < 250), 500, "drawn from the first frame on");
        end

        function replayPlaysInRealTimeAndLeavesMatlabFree(testCase)
            % Without a file nothing is written and the call returns before the flight is over (#259: the desktop offered to
            % force quit). The playback lasts as long as the flight, also when frames are skipped.
            testCase.addTeardown(@() vizTest.closeReplay());
            folder = testCase.applyFixture(matlab.unittest.fixtures.WorkingFolderFixture).Folder;
            log = vizTest.syntheticLog(4);
            begin = tic;
            [n, written] = viz.replay3d(log, vizTest.fourRotors(), FrameRate = 10);   % 5 samples per frame
            testCase.verifyNumElements(vizTest.player(), 1, "still playing when the call is back");
            testCase.verifyLessThan(toc(begin), 4, "back before the flight is over");
            testCase.verifyEqual(n, 0); testCase.verifyEqual(written, "");
            fig = vizTest.replayWindow();
            testCase.assertNumElements(fig, 1);
            shown = strings(0, 1); trail = zeros(0, 1); clock = tic;
            while ~isempty(vizTest.player()) && toc(clock) < 30
                pause(0.05);
                shown(end + 1, 1) = vizTest.readout(fig); %#ok<AGROW>
                trail(end + 1, 1) = height(vizTest.trail(fig)); %#ok<AGROW>
            end
            testCase.verifyEmpty(vizTest.player(), "the timer is gone at the end");
            testCase.verifyGreaterThanOrEqual(toc(begin), 4, "not faster than the flight");
            testCase.verifyLessThan(toc(clock), 6, "not slower than the flight");
            testCase.verifyGreaterThan(numel(unique(shown)), 5, "frames between the first and the last");
            testCase.verifyGreaterThan(numel(unique(trail)), 5, "the trail grows");
            pos = log.signals.vehicle_local_position;
            testCase.verifyEqual(vizTest.trail(fig), [pos.x([1:5:200, 201]), pos.y([1:5:200, 201]), pos.z([1:5:200, 201])], ...
                "the whole trail at the end, one point per frame and the last one");
            drawn = findall(fig, "-property", "ZData");
            testCase.verifyTrue(all(arrayfun(@(h) all(isfinite([h.XData(:); h.YData(:); h.ZData(:)])), drawn)), "arms, rotors and nose are drawn");
            testCase.verifyEmpty(fig.DeleteFcn, "the window does not keep the log");
            testCase.verifySubstring(vizTest.readout(fig), "t = 4.00 s", "the last frame stays on screen");
            testCase.verifyEmpty(setdiff(string({dir(folder).name}), [".", ".."]), "no file");
        end

        function replayDrawsTheThrustAxes(testCase)
            % Issue #359: one line per rotor from the hub along axis_frd; without that field the replay has none.
            testCase.addTeardown(@() vizTest.closeReplay());
            pRotor = vizTest.fourRotors();
            log = vizTest.syntheticLog(1);
            viz.replay3d(log, pRotor, Visible=false);
            testCase.verifyEmpty(findall(vizTest.replayWindow(), "Tag", "thrust_axis"));
            q = [0.8; 0.4; -0.2; 0.4];   % unit, all three axes turned; one attitude for the whole flight
            log.signals.vehicle_attitude.q(:, :) = repmat(q', height(log.signals.vehicle_attitude), 1);
            axes = [0.6 0 0 0; 0 -0.6 0 0; -0.8 -0.8 -1 -1];
            for i = 1:4, pRotor(i).axis_frd = axes(:, i); end
            viz.replay3d(log, pRotor, Visible=false);
            lines = findall(vizTest.replayWindow(), "Tag", "thrust_axis");
            testCase.assertNumElements(lines, 4);
            t = tic;
            while any(isnan([lines.XData])) && toc(t) < 10, pause(0.05); end
            halt = vizTest.player();
            if ~isempty(halt), stop(halt); end   % the body stands still while it is compared
            testCase.assertFalse(any(isnan([lines.XData])), "drawn within 10 s");
            hubs = [pRotor.position_frd_m];
            first = zeros(3, 4); along = zeros(3, 4);
            for i = 1:4
                first(:, i) = [lines(i).XData(1); lines(i).YData(1); lines(i).ZData(1)];
                along(:, i) = [diff(lines(i).XData); diff(lines(i).YData); diff(lines(i).ZData)];
            end
            R = frames.quatToDcm(q);   % body to world
            centre = mean(first, 2);   % the hubs lie around the body origin
            for i = 1:4
                [distance, k] = min(vecnorm(first - centre - R * hubs(:, i)));
                testCase.verifyEqual(distance, 0, "AbsTol", 1e-9, "a line starts at hub " + i);
                testCase.verifyEqual(along(:, k), 0.5 * norm([0.2 0.2]) * R * axes(:, i), "AbsTol", 1e-9, "and runs along its axis");
            end
            pRotor(2).axis_frd = [0 0 -1];
            testCase.verifyError(@() viz.replay3d(log, pRotor, Visible=false), "viz:rotor");
        end

        function aStandstillDoesNotSkipTheFlight(testCase)
            % #259: MATLAB stood still for 12 s and more after the replay opened. The bound holds on a machine of any speed:
            % the flight moves with the clock, and by 1 s at most over the standstill.
            testCase.addTeardown(@() vizTest.closeReplay());
            log = vizTest.syntheticLog(60); rotors = vizTest.fourRotors();
            standstill = 4; begin = tic;
            viz.replay3d(log, rotors);
            fig = vizTest.replayWindow();
            t = vizTest.player();
            before = t.TasksExecuted;
            java.lang.Thread.sleep(1000 * standstill);   % one call: no callback runs meanwhile
            clock = tic;
            while isvalid(t) && t.TasksExecuted < before + 2 && toc(clock) < 120, pause(0.05); end
            testCase.assertTrue(isvalid(t), "still playing");
            testCase.assertGreaterThanOrEqual(t.TasksExecuted, before + 2, "a frame after the standstill");
            shown = str2double(extractBetween(vizTest.readout(fig), "t = ", " s"));
            testCase.verifyGreaterThan(shown, 0);
            testCase.verifyLessThanOrEqual(shown, toc(begin) - standstill + 1 + 0.01);
        end

        function closingOrRestartingTheReplayEndsIt(testCase)
            testCase.addTeardown(@() vizTest.closeReplay());
            log = vizTest.syntheticLog(20);
            viz.replay3d(log, vizTest.fourRotors());
            old = {vizTest.replayWindow(), vizTest.player()};
            viz.replay3d(log, vizTest.fourRotors());
            pause(0.5);
            testCase.verifyFalse(isgraphics(old{1}), "the second replay replaces the first");
            testCase.verifyFalse(isvalid(old{2}));
            fig = vizTest.replayWindow();
            testCase.assertNumElements(fig, 1);
            testCase.assertNumElements(vizTest.player(), 1);
            testCase.verifyEqual(string(vizTest.player().Running), "on");
            testCase.verifyGreaterThan(vizTest.player().TasksExecuted, 0);
            close(fig);
            pause(0.2);
            testCase.verifyEmpty(vizTest.player(), "closing the window ends the playback");
        end

        function anErrorInAFrameLeavesNoTimer(testCase)
            testCase.addTeardown(@() vizTest.closeReplay());
            viz.replay3d(vizTest.syntheticLog(20), vizTest.fourRotors());
            clf(vizTest.replayWindow());   % the next frame has nothing to draw on
            clock = tic;
            while ~isempty(vizTest.player()) && toc(clock) < 5, pause(0.05); end
            testCase.verifyEmpty(vizTest.player());
            testCase.verifyEmpty(vizTest.replayWindow().DeleteFcn);
        end

        function aTimerDeletedByOthersDoesNotBreakTheWindow(testCase)
            testCase.addTeardown(@() vizTest.closeReplay());
            viz.replay3d(vizTest.syntheticLog(20), vizTest.fourRotors());
            fig = vizTest.replayWindow();
            t = vizTest.player();
            t.StopFcn = ""; stop(t); delete(t);   % the window still has its DeleteFcn
            onDelete = fig.DeleteFcn;
            onDelete(fig, []);   % called here: MATLAB only prints the error of a callback
            close(fig);
            testCase.verifyFalse(isgraphics(fig));
        end

        function anErrorBeforeTheFirstFrameLeavesNoWindow(testCase)
            before = findall(groot, "Type", "figure");
            pRotor = struct("position_frd_m", {[0.2; 0.2; 0], [-0.2; -0.2; 0]}, "spin_dir", {[1 1 1], 1});   % 4 colours for 2 rotors
            testCase.verifyError(@() viz.replay3d(vizTest.syntheticLog(1), pRotor), ?MException);
            testCase.verifyEmpty(setdiff(findall(groot, "Type", "figure"), before));
            testCase.verifyEmpty(vizTest.player());
        end

        function replayRejectsAMissingSignalAndEmptyGeometry(testCase)
            log = vizTest.syntheticLog(1);
            pRotor = struct("position_frd_m", {[0.2; 0.2; 0]}, "spin_dir", {1});
            testCase.verifyError(@() viz.replay3d(log, struct("position_frd_m", {}), "x.mp4"), "viz:rotor");
            log.signals = rmfield(log.signals, "takeoff_status");
            testCase.verifyError(@() viz.replay3d(log, pRotor, "x.mp4"), "viz:log");
        end

        function plotSetOnARunFlightLog(testCase)
            log = sharedFlight.model(runLoopGoldenTest.firstFlight());
            result = viz.plotSet(log);
            testCase.addTeardown(@() vizTest.closeFigures(result));
            testCase.verifyEqual(numel(result.axes), 9);
            testCase.verifyEqual(string(result.axes(7).Title.String), "Motor speeds");
            testCase.verifyEqual(numel(result.panels(7).series), 4, "four rotors");
            testCase.verifyEqual(string(arrayfun(@(a) string(a.Title.String), result.axes)), ...
                ["Attitude", "Body rates", "Position NED", "Velocity NED", "Thrust setpoint", "Torque setpoint", "Motor speeds", ...
                "Flight phase", "Saturation"], "all nine titles");
            for k = 1:9
                for s = result.panels(k).series
                    testCase.verifyNotEmpty(s.t_s, "panel " + k);
                    testCase.verifyTrue(all(isfinite(s.y), "all") || s.kind == "setpoint", "finite estimate and actuator data, panel " + k);
                end
            end
            again = viz.plotData(log);
            testCase.verifyEqual(again, result.panels, "same log, same plotted data");
        end
    end
end
