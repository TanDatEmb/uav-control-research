classdef modelEquivalenceTest < matlab.unittest.TestCase
    % models/uav_first_flight.slx against tools/run_loop.m (issue #56). The committed model is the one simulated; a
    % fresh build of tools/build_first_flight_model.m must give the same canonical dump (tools/model_dump.m).
    % Tolerances are the issue's: position 1e-6 m and applied motor command 1e-9 rad/s over the whole run, same time
    % stamps (rows, and times within 1e-12 s: Simulink computes the time of step k in its own way, run_loop as k*dt0).
    % Needs the project open (bus types from model_data.sldd).

    properties (Constant)
        Model = "uav_first_flight";
        % Rate crossings: Rate Transition block, source and destination sample time names in p. Every crossing is a
        % zero-order hold without delay; the delays run_loop has live in Unit Delays (DelayTable).
        Crossings = struct( ...
            "rt_x_g1", ["dt0", "dt1"], "rt_force_g1", ["dt0", "dt1"], "rt_torque_g1", ["dt0", "dt1"], ...
            "rt_attitude_g2", ["dt1", "dt2"], "rt_local_position_g3", ["dt1", "dt3"], ...
            "rt_angular_velocity_g3", ["dt1", "dt3"], "rt_acceleration_g3", ["dt1", "dt3"], ...
            "rt_thrust_g3", ["dt1", "dt3"], "rt_cmd_g0", ["dt1", "dt0"], "rt_rates_sp_g1", ["dt2", "dt1"], ...
            "rt_attitude_sp_g2", ["dt3", "dt2"], "rt_attitude_sp_g1", ["dt3", "dt1"], "rt_armed_g1", ["dt3", "dt1"], ...
            "rt_land_detected_g1", ["dt3", "dt1"]);
        % Unit Delays: block, initial condition, sample time (the delays of run_loop, PR table).
        % Unit Delays: block, initial condition, sample time, source port, destination ports (sorted).
        DelayTable = [ ...
            "x_k", "ic.x0", "p.dt0", "rigid_body/1", "rigid_body/1 rotor_environment/1 rt_x_g1/1"; ...
            "force_prev", "ic.force", "p.dt0", "wrench_sum/1", "rt_force_g1/1"; ...
            "torque_prev", "ic.torque", "p.dt0", "wrench_sum/2", "rt_torque_g1/1"; ...
            "cmd_delay", "ic.actuator_outputs", "p.dt1", "rate_control/7", "rt_cmd_g0/1"; ...
            "sat_pos_delay", "ic.sat_pos", "p.dt1", "rate_control/8", "rate_control/6"; ...
            "sat_neg_delay", "ic.sat_neg", "p.dt1", "rate_control/9", "rate_control/7"; ...
            "thrust_delay", "ic.thrust_g1", "p.dt1", "rate_control/2", "rt_thrust_g3/1"; ...
            "land_delay", "ic.land_detected", "p.dt3", "land_detector/1", ...
            "flight_sequencer/2 position_control/5 rt_land_detected_g1/1 takeoff/2"];
    end

    properties (TestParameter)
        crossing = {'rt_x_g1', 'rt_force_g1', 'rt_torque_g1', 'rt_attitude_g2', 'rt_local_position_g3', ...
            'rt_angular_velocity_g3', 'rt_acceleration_g3', 'rt_thrust_g3', 'rt_cmd_g0', 'rt_rates_sp_g1', ...
            'rt_attitude_sp_g2', 'rt_attitude_sp_g1', 'rt_armed_g1', 'rt_land_detected_g1'};   % = fieldnames(Crossings)
    end

    properties
        Root
        Loop        % run_loop log, first flight 45 s
        Flight      % run_flight log, same cfg
        WallTime    % s, run_flight of the 45 s run, compile included
    end

    methods (TestClassSetup)
        function setUp(testCase)
            testCase.Root = string(fileparts(fileparts(mfilename("fullpath"))));
            for folder = ["src", "tools", "tests", "config", "config/vehicle", "config/alloc", "config/ctrl", ...
                    "config/estimator", "config/profiles", "config/env", "config/power"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(testCase.Root, folder)));
            end
            cache = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            previous = Simulink.fileGenControl("getConfig");
            Simulink.fileGenControl("set", "CacheFolder", cache.Folder, "CodeGenFolder", cache.Folder);
            testCase.addTeardown(@() Simulink.fileGenControl("set", "CacheFolder", previous.CacheFolder, ...
                "CodeGenFolder", previous.CodeGenFolder));
            testCase.addTeardown(@() modelEquivalenceTest.close());
            modelEquivalenceTest.close();
            cfg = runLoopGoldenTest.firstFlight();
            testCase.Loop = run_loop(cfg);
            clock = tic;
            testCase.Flight = run_flight(cfg);
            testCase.WallTime = toc(clock);
        end
    end

    methods
        function f = file(testCase)
            % The committed model, loaded by file: models/ stays off the path, so a build in a temporary folder
            % is never shadowed.
            f = fullfile(testCase.Root, "models", modelEquivalenceTest.Model + ".slx");
        end
    end

    methods (Static)
        function close()
            for name = [modelEquivalenceTest.Model, "rt_probe"]
                if bdIsLoaded(name), close_system(name, 0); end
            end
        end

        function name = portName(model, port)
            name = extractAfter(string(get_param(port, "Parent")), model + "/") + "/" + string(get_param(port, "PortNumber"));
        end

        function [dp, dc, dt] = differences(a, b)
            dp = max(abs(a.state(:, 1:3) - b.state(:, 1:3)), [], 2);
            dc = max(abs(a.motor_cmd_rad_s - b.motor_cmd_rad_s), [], 2);
            dt = max(abs(a.time_s - b.time_s));
        end

        function text = firstTime(t, d, th)
            i = find(d > th, 1);
            if isempty(i)
                text = "none";
            else
                text = sprintf("%.4f s", t(i));
            end
        end

        function text = report(name, a, dp, dc, dt)
            first = @(d, th) modelEquivalenceTest.firstTime(a.time_s, d, th);
            text = sprintf("%s: max position difference %.3g m (first > 1e-6 m: %s), max applied command difference " ...
                + "%.3g rad/s (first > 1e-9: %s; max at %.4f s), max time difference %.3g s", name, max(dp), ...
                first(dp, 1e-6), max(dc), first(dc, 1e-9), a.time_s(find(dc == max(dc), 1)), dt);
        end

        function [y, t] = probe(settings, fromTs, toTs, folder)
            % Source at fromTs outputs its hit count n = 0, 1, 2, ... (a step at every hit); the Rate Transition with
            % the given settings; the destination at toTs; the log of what the destination reads.
            name = "rt_probe";
            new_system(name);
            set_param(name, "Solver", "FixedStepDiscrete", "SolverType", "Fixed-step", "FixedStep", num2str(0.00025), ...
                "StopTime", "0.1", "EnableMultiTasking", "off", "AutoInsertRateTranBlk", "off");
            add_block("simulink/User-Defined Functions/MATLAB Function", name + "/src");
            chart = sfroot().find("-isa", "Stateflow.EMChart", "Path", char(name + "/src"));
            chart.Script = sprintf('function y = src()\npersistent n\nif isempty(n), n = 0; end\ny = n;\nn = n + 1;\nend');
            chart.ChartUpdate = "DISCRETE";
            chart.SampleTime = sprintf("%.17g", fromTs);
            add_block("simulink/Signal Attributes/Rate Transition", name + "/RT", "Integrity", settings.Integrity, ...
                "Deterministic", settings.Deterministic, "X0", "-1", "OutPortSampleTime", sprintf("%.17g", toTs));
            add_block("simulink/User-Defined Functions/MATLAB Function", name + "/dst");
            chart = sfroot().find("-isa", "Stateflow.EMChart", "Path", char(name + "/dst"));
            chart.Script = sprintf('function y = dst(u)\ny = u;\nend');
            chart.ChartUpdate = "DISCRETE";
            chart.SampleTime = sprintf("%.17g", toTs);
            add_block("simulink/Sinks/To Workspace", name + "/log", "VariableName", "ylog", "SaveFormat", "Timeseries");
            add_line(name, "src/1", "RT/1");
            add_line(name, "RT/1", "dst/1");
            add_line(name, "dst/1", "log/1");
            save_system(name, fullfile(folder, name + ".slx"));
            out = sim(name);
            close_system(name, 0);
            t = out.ylog.Time(:);
            y = squeeze(out.ylog.Data);
        end
    end

    methods (Test)
        function modelMatchesRunLoop(testCase)
            a = testCase.Loop;
            b = testCase.Flight;
            testCase.assertSize(b.state, size(a.state), "same number of 4 kHz rows");
            [dp, dc, dt] = modelEquivalenceTest.differences(a, b);
            testCase.log(1, modelEquivalenceTest.report("first flight 45 s", a, dp, dc, dt));
            testCase.verifyLessThanOrEqual(dt, 1e-12, "same time stamps");
            testCase.verifyLessThanOrEqual(max(dp), 1e-6, "position, m");
            testCase.verifyLessThanOrEqual(max(dc), 1e-9, "applied motor command, rad/s");
        end

        function modelMatchesRunLoopWithExternalWrench(testCase)
            cfg = runLoopGoldenTest.externalWrench();
            a = run_loop(cfg);
            b = run_flight(cfg);
            testCase.assertSize(b.state, size(a.state));
            [dp, dc, dt] = modelEquivalenceTest.differences(a, b);
            testCase.log(1, modelEquivalenceTest.report("external wrench 2 s", a, dp, dc, dt));
            testCase.verifyLessThanOrEqual(dt, 1e-12);
            testCase.verifyLessThanOrEqual(max(dp), 1e-6);
            testCase.verifyLessThanOrEqual(max(dc), 1e-9);
            cfg.external_wrench = struct("force_frd_n", zeros(3, 1), "torque_frd_nm", zeros(3, 1));
            base = run_loop(cfg);
            testCase.verifyGreaterThan(max(abs(base.state(:, 1:13) - b.state(:, 1:13)), [], "all"), 1e-6, ...
                "the external wrench changes the run");
        end

        function modelHasNoAlgebraicLoops(testCase)
            load_system(testCase.file());
            loops = Simulink.BlockDiagram.getAlgebraicLoops(modelEquivalenceTest.Model);
            testCase.verifyEmpty(loops);
            testCase.verifyEqual(string(get_param(modelEquivalenceTest.Model, "AlgebraicLoopMsg")), "error");
        end

        function everyCrossRateEdgeHasRateTransition(testCase)
            model = modelEquivalenceTest.Model;
            load_system(testCase.file());
            testCase.verifyEqual(string(get_param(model, "AutoInsertRateTranBlk")), "off");
            testCase.verifyEqual(string(get_param(model, "EnableMultiTasking")), "off");
            feval(model, [], [], [], "compile");
            terminate = onCleanup(@() feval(model, [], [], [], "term"));
            lines = find_system(model, "SearchDepth", 1, "FindAll", "on", "Type", "line");
            crossings = strings(0, 1);
            rates = [];
            for line = reshape(lines, 1, [])
                % Both ends of every line run at one rate (a constant source may feed any rate); a rate change
                % happens only inside a Rate Transition block.
                src = get_param(line, "SrcPortHandle");
                ts = get_param(src, "CompiledSampleTime");
                for dst = reshape(get_param(line, "DstPortHandle"), 1, [])
                    td = get_param(dst, "CompiledSampleTime");
                    if ~(isequal(ts, td) || isinf(ts(1)))
                        crossings(end + 1) = modelEquivalenceTest.portName(model, src) + " -> " ...
                            + modelEquivalenceTest.portName(model, dst); %#ok<AGROW>
                    end
                end
            end
            testCase.verifyEmpty(crossings, "lines whose two ends run at different rates");
            rates = [];
            for block = string(find_system(model, "SearchDepth", 1, "BlockType", "SubSystem"))'
                ts = get_param(block, "CompiledSampleTime");
                rates(end + 1) = ts(1); %#ok<AGROW>
            end
            p = models.firstFlightSetup();
            testCase.verifyEqual(sort(unique(rates)), [p.dt0 p.dt1 p.dt2 p.dt3], "AbsTol", 1e-15, ...
                "the MATLAB Function blocks run in the four rate groups");
            rt = string(find_system(model, "SearchDepth", 1, "BlockType", "RateTransition"));
            testCase.verifyEqual(sort(extractAfter(rt, model + "/")), ...
                sort(string(fieldnames(modelEquivalenceTest.Crossings))), "one Rate Transition per crossing of the table");
            for block = rt'
                ports = get_param(block, "PortHandles");
                rates = modelEquivalenceTest.Crossings.(extractAfter(block, model + "/"));
                actual = [get_param(ports.Inport(1), "CompiledSampleTime"); get_param(ports.Outport(1), "CompiledSampleTime")];
                testCase.verifyEqual(actual(:, 1)', [p.(rates(1)), p.(rates(2))], "AbsTol", 1e-15, block + " from -> to");
            end
        end

        function rateCrossingHasNoDelay(testCase, crossing)
            % Block-level timing of one crossing: with the model's settings, the destination reads at each of its hits
            % the source value of the latest source hit at or before it (zero-order hold, no added delay).
            model = modelEquivalenceTest.Model;
            load_system(testCase.file());
            block = model + "/" + crossing;
            p = models.firstFlightSetup();
            rates = modelEquivalenceTest.Crossings.(crossing);
            fromTs = p.(rates(1));
            toTs = p.(rates(2));
            testCase.verifyEqual(string(get_param(block, "OutPortSampleTime")), "p." + rates(2));
            settings = struct("Integrity", get_param(block, "Integrity"), "Deterministic", get_param(block, "Deterministic"));
            folder = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture).Folder;
            [y, t] = modelEquivalenceTest.probe(settings, fromTs, toTs, folder);
            expected = floor(round(t / p.dt0) / round(fromTs / p.dt0));   % hit count of the latest source hit <= t
            testCase.verifyEqual(y(:), expected(:), sprintf("%s (%s -> %s)", crossing, rates(1), rates(2)));
        end

        function delaysMatchRunLoop(testCase)
            % The delays of run_loop (PR delay table): block, initial condition from ic, sample time from p.
            model = modelEquivalenceTest.Model;
            load_system(testCase.file());
            delays = string(find_system(model, "SearchDepth", 1, "BlockType", "UnitDelay"));
            testCase.verifyEqual(sort(extractAfter(delays, model + "/")), sort(modelEquivalenceTest.DelayTable(:, 1)));
            for k = 1:size(modelEquivalenceTest.DelayTable, 1)
                row = modelEquivalenceTest.DelayTable(k, :);
                block = model + "/" + row(1);
                testCase.verifyEqual(string(get_param(block, "InitialCondition")), row(2), block);
                testCase.verifyEqual(string(get_param(block, "SampleTime")), row(3), block);
                ports = get_param(block, "PortHandles");
                in = get_param(get_param(ports.Inport(1), "Line"), "SrcPortHandle");
                testCase.verifyEqual(modelEquivalenceTest.portName(model, in), row(4), block + " input");
                dst = get_param(get_param(ports.Outport(1), "Line"), "DstPortHandle");
                names = arrayfun(@(h) modelEquivalenceTest.portName(model, h), dst);
                testCase.verifyEqual(strjoin(sort(names), " "), row(5), block + " readers");
            end
        end

        function delaysShowAtEventsInTheModel(testCase)
            % Timing in the model itself: arming at 0.5 s reaches actuator_outputs in the same G1 tick and the rotors
            % one tick later (command delay); the 15 s horizontal step reaches attitude setpoint, rate setpoint and
            % torque at 15.000 s (no added delay); the land detector output changes at the run_loop instant.
            s = testCase.Flight.signals;
            p = models.firstFlightSetup();
            first = @(tt, mask) seconds(tt.Time(find(mask, 1)));
            armed = first(s.actuator_armed, s.actuator_armed.armed);
            testCase.verifyEqual(armed, 0.5, "AbsTol", 1e-9, "armed");
            out = s.actuator_outputs.output(:, 1);
            testCase.verifyEqual(first(s.actuator_outputs, out ~= out(1)), armed, "AbsTol", 1e-9, "actuator_outputs, same tick");
            applied = s.actuator_outputs_applied.output(:, 1);
            testCase.verifyEqual(first(s.actuator_outputs_applied, applied ~= applied(1)), armed + p.dt1, "AbsTol", 1e-9, ...
                "applied one G1 tick later");
            step = 15;
            for name = ["vehicle_attitude_setpoint", "rates_sp", "torque_sp"]
                tt = s.(name);
                t = seconds(tt.Time);
                before = find(t < step - 1e-9, 1, "last");
                at = find(abs(t - step) < 1e-9, 1);
                data = tt{:, 1};
                testCase.verifyNotEqual(data(at, :), data(before, :), name + " responds at 15.000 s");
            end
            landed = s.vehicle_land_detected.landed;
            t = seconds(s.vehicle_land_detected.Time);
            k = find(~landed, 1);
            loop = testCase.Loop;
            testCase.verifyEqual(t(k), loop.time_s(find(~loop.landed, 1)), "AbsTol", 1e-9, "takeoff detected as in run_loop");
        end

        function shortRunLogsAreNotTransposed(testCase)
            % 0.004 s: three G1 samples of the 3x1 torque_sp (a 3x3 block of data that a wrong orientation would
            % transpose), compared with run_loop row by row; the external torque makes the rows differ.
            cfg = runLoopGoldenTest.externalWrench();
            cfg.duration_s = 0.004;
            a = run_loop(cfg);
            b = run_flight(cfg);
            torque = b.signals.torque_sp;
            testCase.assertSize(torque.Data, [3 3]);
            testCase.assertNotEqual(torque.Data, torque.Data', "not symmetric, so a transpose would show");
            rows = round(seconds(torque.Time) / 0.00025) + 1;
            testCase.verifyEqual(torque.Data, a.torque_sp(rows, :), "AbsTol", 1e-12);
        end

        function modelRunsUnderTwoMinutes(testCase)
            [~, host] = system("hostname");
            testCase.log(1, sprintf("run_flight 45 s on %s: %.1f s wall clock, compile included (sim alone %.1f s)", ...
                strtrim(host), testCase.WallTime, testCase.Flight.sim_time_s));
            testCase.verifyLessThan(testCase.WallTime, 120);
        end

        function rotorTelemetryLoggedWithNaNInUnusedSlots(testCase)
            tel = testCase.Flight.signals.rotor_telemetry;
            testCase.verifyEqual(height(tel), size(testCase.Flight.state, 1), "logged at every G0 step");
            for name = ["rotor_speed_rad_s", "rotor_thrust_n", "motor_current_a", "battery_current_a", "esc_duty", ...
                    "winding_temperature_degc"]
                testCase.verifySize(tel.(name), [height(tel), 12], name);
                testCase.verifyTrue(all(isnan(tel.(name)(:, 5:12)), "all"), name + " slots 5-12 NaN");
                testCase.verifyTrue(all(isfinite(tel.(name)(:, 1:4)), "all"), name + " slots 1-4 finite");
            end
            testCase.verifyClass(tel.propeller_model_valid, "logical");
            testCase.verifyFalse(any(tel.propeller_model_valid(:, 5:12), "all"), "slots 5-12 false");
            testCase.verifyTrue(all(tel.propeller_model_valid(:, 1:4), "all"), "slots 1-4 true at L0");
        end

        function rotorParametersAndBusesWork(testCase)
            % p_rotor(i) 3-vector fields reach the blocks and the RotorWrench bus carries 3x12 columns: the logged
            % rotor wrench summed in MATLAB with p_rotor gives the logged block wrench, and the hub positions matter.
            s = testCase.Flight.signals;
            p = models.firstFlightSetup();
            testCase.verifySize(p.rotor(1).position_frd_m, [3 1]);
            testCase.verifySize(p.rotor(1).axis_frd, [3 1]);
            testCase.verifySize(s.rotor_wrench.force_frd_n, [height(s.rotor_wrench), 36]);
            k = find(seconds(s.state.Time) >= 20, 1);   % in flight, moving north
            wrench = struct("force_frd_n", reshape(s.rotor_wrench.force_frd_n(k, :), 3, 12), ...
                "moment_frd_nm", reshape(s.rotor_wrench.moment_frd_nm(k, :), 3, 12));
            testCase.verifyTrue(all(isnan(wrench.force_frd_n(:, 5:12)), "all"), "unused force columns NaN");
            testCase.verifyTrue(all(isnan(wrench.moment_frd_nm(:, 5:12)), "all"), "unused moment columns NaN");
            [force, torque] = plant.wrenchSum(wrench, p.rotor, p.body_aero, p.external_wrench);
            testCase.verifyEqual(force, s.force_frd_n.Data(k, :)', "AbsTol", 1e-12);
            testCase.verifyEqual(torque, s.torque_frd_nm.Data(k, :)', "AbsTol", 1e-12);
            moved = p.rotor;
            for i = 1:numel(moved)
                moved(i).position_frd_m = zeros(3, 1);
            end
            [~, torqueAtOrigin] = plant.wrenchSum(wrench, moved, p.body_aero, p.external_wrench);
            testCase.verifyGreaterThan(max(abs(torqueAtOrigin - torque)), 1e-6, "hub positions change the torque");
            testCase.verifyEqual(size(s.actuator_outputs_applied.output, 2), 16, "actuator_outputs 16 to 12 slots");
        end

        function everyFunctionCompiles(testCase)
            % The model compiles every function its blocks call (simulation code of the MATLAB Function blocks),
            % ctrl.rateControlResetIntegral included (it has no codegen test of its own).
            model = modelEquivalenceTest.Model;
            load_system(testCase.file());
            set_param(model, "SimulationCommand", "update");
            scripts = string({sfroot().find("-isa", "Stateflow.EMChart").Script});
            scripts = strjoin(scripts(contains(string({sfroot().find("-isa", "Stateflow.EMChart").Path}), model + "/")));
            for name = ["plant.rotorEnvironment", "propulsion.rotorArrayStep", "plant.wrenchSum", "plant.rk4Step", ...
                    "plant.contactWrench", "plant.rigidBodyDerivative", "plant.truthTopics", "estimator.truthToEstimate", ...
                    "ctrl.rateControlResetIntegral", "ctrl.rateControl", "alloc.allocate", "alloc.motorOutput", ...
                    "ctrl.saturationFlags", "ctrl.attitudeControl", "ctrl.flightSequencer", "ctrl.takeoffStep", ...
                    "ctrl.positionControl", "ctrl.landDetector"]
                testCase.verifyTrue(contains(scripts, name + "("), name);
            end
            % Disarmed at the start: the reset branch runs (the vehicle is disarmed for the first 0.5 s).
            testCase.verifyFalse(testCase.Flight.signals.actuator_armed.armed(1));
        end

        function modelMatchesBuildScript(testCase)
            model = modelEquivalenceTest.Model;
            modelEquivalenceTest.close();
            load_system(testCase.file());
            committed = model_dump(model);
            close_system(model, 0);
            folder = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture).Folder;
            file = build_first_flight_model(folder);
            load_system(file);
            built = model_dump(model);
            close_system(model, 0);
            testCase.verifyEqual(built, committed, "rebuild the model with tools/build_first_flight_model.m");
        end

        function modelRunsFromItsOwnWorkspace(testCase)
            % Opens and runs with nothing but the project: the model workspace runs models.firstFlightSetup, the model
            % cannot see the base workspace, and run_flight leaves the file clean.
            model = modelEquivalenceTest.Model;
            modelEquivalenceTest.close();
            % Only what the project gives: no config subfolder and no tests/ on the path while the model loads.
            saved = path;
            restorePath = onCleanup(@() path(saved));
            for folder = ["config", "config/vehicle", "config/alloc", "config/ctrl", "config/estimator", ...
                    "config/profiles", "config/env", "config/power", "tests"]
                if contains(path, fullfile(testCase.Root, folder) + pathsep)
                    rmpath(fullfile(testCase.Root, folder));
                end
            end
            testCase.assertEmpty(which("rigid_body_params"), "config/vehicle is off the path");
            load_system(testCase.file());
            testCase.verifyEqual(string(get_param(model, "EnableAccessToBaseWorkspace")), "off");
            workspace = get_param(model, "ModelWorkspace");
            testCase.verifyEqual(string(workspace.DataSource), "MATLAB Code");
            testCase.verifyTrue(hasVariable(workspace, "p") && hasVariable(workspace, "ic"));
            out = sim(Simulink.SimulationInput(model).setModelParameter("StopTime", "0.1"));
            testCase.verifyEmpty(out.ErrorMessage);
            testCase.verifyFalse(bdIsDirty(model), "sim leaves the model clean");
            path(saved);
            run_flight(runLoopGoldenTest.externalWrench());
            testCase.verifyFalse(bdIsDirty(model), "run_flight leaves the model clean");
        end
    end
end
