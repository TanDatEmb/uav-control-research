classdef modelTunableTest < matlab.unittest.TestCase
    % Tunable values of models/uav_first_flight.slx (issue #98, ADR-0006 D51 and D52): k (gains, setpoints, disturbance) and
    % ic (initial state) act without a recompile, p too outside Fast Restart (tests/modelRebuildTest.m), and every value exists once. A run under Fast Restart must
    % equal a separate run of the same cfg bit for bit: same code, same input.
    % Needs the project open (bus types and selectors from model_data.sldd).

    properties (Constant)
        Model = "uav_first_flight"
        % Every gain, a value that acts, and the scenario in which it does (cfg functions below).
        Gains = { ...
            "air", {"MC_ROLLRATE_P", 0.1; "MC_ROLLRATE_I", 0.4; "MC_ROLLRATE_D", 0.002; "MC_ROLLRATE_FF", 0.05; ...
            "MC_ROLLRATE_K", 0.8; "MC_RR_INT_LIM", 1e-5; "MC_PITCHRATE_P", 0.1; "MC_PITCHRATE_I", 0.4; ...
            "MC_PITCHRATE_D", 0.002; "MC_PITCHRATE_FF", 0.05; "MC_PITCHRATE_K", 0.8; "MC_PR_INT_LIM", 1e-5; ...
            "MC_YAWRATE_P", 0.1; "MC_YAWRATE_I", 0.4; "MC_YAWRATE_D", 0.002; "MC_YAWRATE_FF", 0.05; ...
            "MC_YAWRATE_K", 0.8; "MC_YR_INT_LIM", 1e-5; "MC_YAW_TQ_CUTOFF", 4; "MC_ROLL_P", 5; "MC_PITCH_P", 5; ...
            "MC_YAW_P", 2; "MC_YAW_WEIGHT", 0.6; "MC_ROLLRATE_MAX", 1; "MC_PITCHRATE_MAX", 1; "MC_YAWRATE_MAX", 1; ...
            "MC_REF_W_N", 30; "MC_REF_FF", 0; "MC_REF_FF_MAX", 0.1; "MPC_XY_P", 0.5; "MPC_Z_P", 0.5; ...
            "MPC_XY_VEL_P_ACC", 2.5; "MPC_XY_VEL_I_ACC", 0.8; "MPC_XY_VEL_D_ACC", 0.1; "MPC_Z_VEL_P_ACC", 8; ...
            "MPC_Z_VEL_D_ACC", 0.1; "MPC_XY_VEL_MAX", 0.5; "MPC_Z_VEL_MAX_UP", 0.5; ...
            "MPC_THR_MAX", 0.7; "MPC_THR_XY_MARG", 0.01; "MPC_VELD_LP", 3; ...
            "MPC_THR_HOVER", 0.55; "IMU_GYRO_CUTOFF", 30; "IMU_DGYRO_CUTOFF", 10}; ...
            "ground", {"MPC_Z_VEL_I_ACC", 1; "MPC_Z_VEL_MAX_DN", 0.3; ...
            "MPC_TILTMAX_LND", 0; "MPC_TILTMAX_AIR", 0.5; "MPC_THR_MIN", 0.3; ...
            "MPC_TKO_RAMP_T", 2; "MPC_LAND_SPEED", 0.1; ...
            "LNDMC_Z_VEL_MAX", 0.05; "LNDMC_XY_VEL_MAX", 0.01; "LNDMC_ROT_MAX", 0.001; "COM_SPOOLUP_TIME", 0.5; ...
            "COM_DISARM_LAND", 1}; ...
            "mission", {"MPC_XY_CRUISE", 0.5; "MPC_Z_V_AUTO_UP", 0.4; "MPC_Z_V_AUTO_DN", 0.3; "MPC_XY_ERR_MAX", 0.2; ...
            "MPC_ACC_HOR", 0.5; "MPC_ACC_UP_MAX", 0.5; "MPC_ACC_DOWN_MAX", 0.5; "MPC_JERK_AUTO", 1; ...
            "MPC_YAWRAUTO_MAX", 10; "MPC_YAWRAUTO_ACC", 5}}
        % Limited to MPC_Z_VEL_MAX_UP by ctrl.positionParams, but no function reads the result yet.
        Unread = "MPC_TKO_SPEED"
        ThroughIc = ["COM_SPOOLUP_TIME", "COM_DISARM_LAND"]   % times that the Init functions put into the state
        % In the scenario air also MPC_THR_HOVER: as in PX4 it is only the start value there, until the estimate is valid (#58).
    end

    properties (TestParameter)
        scenario = {'air', 'attitude', 'ground', 'mission'}
    end

    properties
        File
    end

    methods (TestClassSetup)
        function setUp(testCase)
            root = string(fileparts(fileparts(mfilename("fullpath"))));
            testCase.File = fullfile(root, "models", testCase.Model + ".slx");
            for folder = ["src", "tools", "tests", "config", "config/vehicle", "config/alloc", "config/ctrl", ...
                    "config/estimator", "config/profiles", "config/env", "config/power", "config/scenario"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
            cache = sharedFlight.cache();
            previous = Simulink.fileGenControl("getConfig");
            Simulink.fileGenControl("set", "CacheFolder", cache, "CodeGenFolder", cache);
            testCase.addTeardown(@() Simulink.fileGenControl("set", "CacheFolder", previous.CacheFolder, ...
                "CodeGenFolder", previous.CodeGenFolder));
        end
    end

    methods (TestMethodSetup)
        function freshModel(testCase)
            testCase.addTeardown(@() modelEquivalenceTest.close());
            modelEquivalenceTest.close();
        end
    end

    methods (Static)
        function cfg = air()
            % Moving and turning in the air, towards a point 5 m up and to the side, thrust near its limit, 0.6 s.
            cfg = struct("duration_s", 0.6, "initial_state", [0; 0; -10; 1; 0.5; 0; 1; 0; 0; 0; 0.3; -0.2; 0.2], ...
                "attitude_control", true, "thrust_sp", [0; 0; -loopAttitudeStepTest.hoverThrust("x500_corrected")], ...
                "position_control", true, "position_sp_times_s", [0 0.2], "position_sp", [3 4; -2 -2; -12 -15], ...
                "yaw_sp", 0.5, "gains", struct("MC_REF_FF", 0.5, "MPC_THR_MAX", 0.65), ...
                "external_wrench_events", struct("start_s", 0.1, "duration_s", 0.2, "force_frd_n", [1; 0; 0], ...
                "torque_frd_nm", [0; 0.02; 0]), "seed", 1);
            cfg.environment = environment_params().environment_params;   % turbulence, so the noise table acts
            cfg.environment.level.wind = env.WindModel.dryden;
            cfg.environment.wind_ned_m_s = [4; 0; 0];
        end

        function cfg = attitude()
            cfg = rmfield(modelTunableTest.air(), ["position_sp_times_s", "position_sp", "yaw_sp"]);
            cfg.position_control = false;
            cfg.attitude_sp_times_s = [0 0.1];
            cfg.attitude_sp_q = [[1; 0; 0; 0], frames.quatFromRotationVector([0.1; 0; 0])];
        end

        function cfg = ground()
            % A short flight: off the ground, 0.6 m up and a little north, landing, disarmed after 13 s.
            [~, ~, cfg] = models.firstFlightSetup();
            cfg.duration_s = 13;
            cfg.flight_sequence.arm_time_s = 0.1;
            cfg.flight_sequence.phase_end_s = [5.5 6 6.5];
            cfg.flight_sequence.offset_m = [0.5 0.6 0.6; 0 0 0; -0.6 -0.6 -0.6];
        end

        function cfg = mission()
            % Every kind of segment (#319): up, a smoothed way up and to the side with a turn, one back down, a velocity, an
            % attitude, a step from where the vehicle is and an acceleration.
            m = mission_step_responses();
            hold = m.segments(1);
            hold.position_m = [0; 0; -1.5];
            seg = repmat(hold, 1, 7);
            start = num2cell([0 5 8 10 10.6 11 11.5]);
            [seg.start_s] = start{:};
            [seg(2:3).shaped] = deal(true);
            seg(2).position_m = [3; 1; -3];
            seg(2).yaw_rad = 1;
            seg(4).position_m = [NaN; NaN; -1.5];
            seg(4).velocity_m_s = [0.5; 0; NaN];
            seg(5).position_m = NaN(3, 1);
            seg(5).attitude_rad = [0.1; 0; 0];
            seg(5).thrust = 0.6;
            seg(6).position_m = [0; 0; -0.5];
            seg(6).origin = "here";
            seg(7).position_m = [NaN; NaN; -1.5];
            seg(7).acceleration_m_s2 = [1; 0; NaN];
            m.arm_time_s = 0.1;
            m.duration_s = 12;
            m.segments = seg;
            cfg = mission_config(m);
        end

        function changes = segmentChanges(seg)
            % The segments with one setpoint changed, for every field of ctrl.missionTable.
            changes = repmat({seg}, 1, 12);
            changes{1}(2).start_s = 5.5;
            changes{2}(1).position_m(3) = -1.2;
            changes{3}(4).velocity_m_s(1:2) = [0; 0.5];
            changes{4}(4).velocity_m_s = NaN(3, 1);               % acceleration in place of velocity
            changes{4}(4).acceleration_m_s2 = [1; 0; NaN];
            changes{5}(4).velocity_m_s = NaN(3, 1);               % position in place of velocity
            changes{5}(4).position_m = [1; 0; -1.5];
            changes{6}(2).yaw_rad = 0.5;
            changes{7}(6).origin = "home";
            changes{8}(2).shaped = false;
            changes{9}(5).attitude_rad = [0; 0.1; 0];
            changes{10}(5).thrust = 0.65;
            changes{11}(5) = setfield(seg(6), "start_s", seg(5).start_s);   % no attitude segment
            changes{12}(7).acceleration_m_s2 = [0; 1; NaN];
            changes = [repmat({"mission", ["mission", "segments"]}, 12, 1), cellfun(@(c) {c}, changes, "UniformOutput", false)'];
        end

        function y = outputs(out)
            % What the vehicle does, the air it meets (no level of config/ reacts to wind) and what the flight logic decides.
            flags = out.logsout.get("vehicle_land_detected").Values;
            y = {out.logsout.get("x_k").Values.Data, out.logsout.get("rotor_environment").Values.air_velocity_frd_m_s.Data, out.logsout.get("actuator_armed").Values.armed.Data, ...
                flags.ground_contact.Data, flags.landed.Data, flags.vertical_movement.Data, ...
                flags.horizontal_movement.Data, flags.rotational_movement.Data, out.logsout.get("state_of_charge").Values.Data};
        end

        function names = fields(value)
            % Every field name in a struct, at any depth.
            names = strings(1, 0);
            if ~isstruct(value), return, end
            for name = string(fieldnames(value))'
                names = [names, name, modelTunableTest.fields(value(1).(name))]; %#ok<AGROW>
            end
        end
    end

    methods (Static)
        function k = tunable(cfg)
            [~, ~, ~, k] = models.firstFlightSetup(cfg);
        end

        function yes = finite(value)
            % True when no number at any depth of a struct (array) is NaN or Inf.
            if isstruct(value)
                yes = all(cellfun(@modelTunableTest.finite, struct2cell(value)), "all");
            else
                yes = all(isfinite(double(value)), "all");
            end
        end

        function map = leaves(value, name)
            % Path of every field that is not a struct, with its value.
            map = dictionary(string.empty, {});
            if ~isstruct(value)
                map(name) = {value};
                return
            end
            for field = string(fieldnames(value))'
                inner = modelTunableTest.leaves(value.(field), name + "." + field);
                map(keys(inner)) = values(inner);
            end
        end

        function [names, base, cfgs] = variations(scenario)
            % The cfgs of a scenario that differ from its base in one value each.
            torque = struct("force_frd_n", zeros(3, 1), "torque_frd_nm", [0; 0; 0.01]);
            force = struct("force_frd_n", [0; 0.5; 0], "torque_frd_nm", zeros(3, 1));
            q = frames.quatFromRotationVector([0; 0.1; 0]);
            later = struct("start_s", 0.15, "duration_s", 0.15, "force_frd_n", [1; 0; 0], ...
                "torque_frd_nm", [0; 0.02; 0]);   % the end stays at 0.3 s
            changes = { ...
                "air", "external_wrench", {force}; "air", "external_wrench", {torque}; ...
                "air", "external_wrench_events", {later}; "air", ["external_wrench_events", "duration_s"], {0.1}; ...
                "air", ["external_wrench_events", "force_frd_n"], {[0; 0; 1]}; ...
                "air", ["external_wrench_events", "torque_frd_nm"], {[0.02; 0; 0]}; ...
                "air", "position_sp_times_s", {[0 0.4]}; "air", "position_sp", {[3 4; -2 -1; -12 -15]}; "air", "yaw_sp", {0}; "air", "seed", {2}; ...
                "air", "initial_state_of_charge", {0.5}; ...
                "attitude", "attitude_sp_times_s", {[0 0.2]}; "attitude", "attitude_sp_q", {[[1; 0; 0; 0], q]}; ...
                "attitude", "yawspeed_ff_rad_s", {0.2}; "attitude", "thrust_sp", {[0; 0; -0.5]}; ...
                "ground", ["flight_sequence", "arm_time_s"], {0.2}; "ground", ["flight_sequence", "phase_end_s"], {[5 6 6.5]}; ...
                "ground", ["flight_sequence", "offset_m"], {[0.5 0.6 0.6; 0 0 0; -0.6 -0.6 -0.8]}; ...
                "ground", ["flight_sequence", "land_speed_m_s"], {0.5}; ...
                "ground", ["gains", "MPC_THR_HOVER"], {0.55}; ...   % a second time: on the ground it acts through k, see ThroughIc
                "mission", ["mission", "arm_time_s"], {0.2}};
            changes = [changes; modelTunableTest.segmentChanges(modelTunableTest.mission().mission.segments)];
            changes = changes([changes{:, 1}] == scenario, 2:3);
            for i = find([modelTunableTest.Gains{:, 1}] == scenario)
                for gain = modelTunableTest.Gains{i, 2}'
                    changes(end + 1, :) = {["gains", gain{1}], gain(2)}; %#ok<AGROW>
                end
            end
            base = modelTunableTest.(scenario)();
            cfgs = cell(1, size(changes, 1));
            names = strings(1, numel(cfgs));
            for j = 1:numel(cfgs)
                at = cellstr(changes{j, 1});
                cfgs{j} = setfield(base, at{:}, changes{j, 2}{1});
                names(j) = join(changes{j, 1}, ".");
            end
        end
    end

    methods
        function [y, signals] = separate(testCase, cfg)
            [in, p, ic] = flight_input(cfg, testCase.File);
            out = sim(in);
            y = testCase.outputs(out);
            signals = flight_log(out, p, ic).signals;
        end

        function [y, signals] = fast(testCase, cfgs, keepIc)
            % The outputs of each cfg, all run on one compiled model; signals: every logged signal of the last run.
            % keepIc: which runs take the ic of the first cfg. p goes in once.
            y = cell(size(cfgs));
            [~, p, ic0] = flight_input(cfgs{1}, testCase.File);
            assignin(get_param(testCase.Model, "ModelWorkspace"), "p", models.tunable(p));
            assignin(get_param(testCase.Model, "ModelWorkspace"), "p_mode", models.pMode(p));
            set_param(testCase.Model, "FastRestart", "on");
            off = onCleanup(@() set_param(testCase.Model, "FastRestart", "off"));
            for i = 1:numel(cfgs)
                [in, p, ic] = flight_input(cfgs{i}, testCase.File);
                if keepIc(i)
                    in = in.setVariable("ic", models.tunableIc(ic0), "Workspace", testCase.Model);
                end
                out = testCase.verifyWarningFree(@() sim_flight(in));
                testCase.assertEmpty(out.ErrorMessage);
                testCase.verifyEqual(string(get_param(testCase.Model, "SimulationStatus")), "compiled", "still compiled");
                y{i} = testCase.outputs(out);
            end
            signals = flight_log(out, p, ic).signals;
        end
    end

    methods (Test)
        function gainActsUnderFastRestart(testCase)
            % The gate of D52. Before #98 the changed gain was ignored under Fast Restart (difference 0).
            base = testCase.air();
            changed = base;
            changed.gains.MPC_Z_VEL_P_ACC = 2 * px4_default_gains().px4_default_gains.MPC_Z_VEL_P_ACC;
            moved = base;
            moved.initial_state(1:3) = [1; 2; -20];
            y = testCase.fast({base, changed, moved, base}, false(1, 4));
            expected = {testCase.separate(base), testCase.separate(changed), testCase.separate(moved)};
            testCase.verifyEqual(y, expected([1 2 3 1]), "bit for bit");
            testCase.verifyGreaterThan(max(abs(expected{2}{1} - expected{1}{1}), [], "all"), 1e-3);
            testCase.verifyEqual(y{3}{1}(1, 1:3), [1 2 -20], "initial state");

            % run_loop takes the same cfg (classes 1a and 1b).
            a = run_loop(changed);
            testCase.verifyEqual(y{2}{1}(:, 1:3), a.state(:, 1:3), "AbsTol", 1e-6);
            b = run_flight(changed, testCase.File);
            testCase.verifyEqual(b.motor_cmd_rad_s, a.motor_cmd_rad_s, "AbsTol", 3e-7);
        end

        function everyGainIsInTheTable(testCase)
            [~, ~, ~, k] = models.firstFlightSetup();
            names = testCase.Unread;
            for i = 1:size(testCase.Gains, 1), names = [names; string(testCase.Gains{i, 2}(:, 1))]; end %#ok<AGROW>
            testCase.verifyEqual(sort(names), sort(string(fieldnames(k.gains))));
        end

        function everyTunableValueMovesAnOutput(testCase, scenario)
            % Gains, setpoints and disturbance, each changed alone on one compiled model. ic stays that of the base run, so
            % the change can act through k only. The last run has a new k and ic: all its signals equal a separate run.
            [names, base, cfgs] = testCase.variations(scenario);
            own = struct("air", "gains.MPC_THR_HOVER", "attitude", "thrust_sp", "ground", "gains.COM_SPOOLUP_TIME", "mission", "gains.MPC_ACC_HOR").(scenario);
            coupled = cfgs{names == own};
            throughIc = endsWith(names, testCase.ThroughIc);
            if scenario == "air"   % see ThroughIc
                throughIc = throughIc | names == "gains.MPC_THR_HOVER";
            end
            keepIc = [true, ~throughIc, true, false];
            [y, logs] = testCase.fast([{base}, cfgs, {base, coupled}], keepIc);
            testCase.verifyEqual(y{end - 1}, y{1}, "the base run is back after the changes");
            for i = 1:numel(names)
                testCase.verifyFalse(isequaln(y{i + 1}, y{1}), names(i) + " (change " + i + ") moves an output");
            end
            [~, expected] = testCase.separate(coupled);
            testCase.verifyTrue(isequaln(logs, expected), own + ": every logged signal, bit for bit");
        end

        function everyFieldOfKIsVaried(testCase)
            % The table of variations is complete: every field of k has another value in one of its cfgs.
            all = strings(1, 0);
            changed = strings(1, 0);
            for name = string(testCase.scenario)
                [~, base, cfgs] = testCase.variations(name);
                k0 = testCase.leaves(testCase.tunable(base), "k");
                all = union(all, keys(k0)');
                for cfg = cfgs
                    k = testCase.leaves(testCase.tunable(cfg{1}), "k");
                    for leaf = keys(k)'
                        if ~isequaln(k(leaf), k0(leaf)), changed = union(changed, leaf); end
                    end
                end
            end
            testCase.verifyEqual(setdiff(all, changed), "k.gains." + testCase.Unread);
        end

        function anotherPIsRejectedUnderFastRestart(testCase)
            base = testCase.air();
            [~, p] = flight_input(base, testCase.File);
            assignin(get_param(testCase.Model, "ModelWorkspace"), "p", models.tunable(p));
            assignin(get_param(testCase.Model, "ModelWorkspace"), "p_mode", models.pMode(p));
            set_param(testCase.Model, "FastRestart", "on");
            off = onCleanup(@() set_param(testCase.Model, "FastRestart", "off"));
            base.duration_s = 0.4;
            in = flight_input(base, testCase.File);
            testCase.verifyFalse(ismember("p", string({in.Variables.Name})));
            out = sim(in);
            testCase.verifyEqual(out.logsout.get("x_k").Values.Time(end), 0.4, "AbsTol", 0.01);
            base.mass_factor = 1.1;
            testCase.verifyError(@() flight_input(base, testCase.File), "run_flight:structure");
        end

        function blocksInlineOnlyTheModes(testCase)
            load_system(testCase.File);
            charts = sfroot().find("-isa", "Stateflow.EMChart");
            charts = charts(startsWith(string({charts.Path}), testCase.Model + "/"));
            seen = strings(1, 0);
            for chart = reshape(charts, 1, [])
                for data = reshape(chart.find("-isa", "Stateflow.Data", "Scope", "Parameter"), 1, [])
                    testCase.verifyEqual(logical(data.Tunable), string(data.Name) ~= "p_mode", chart.Path + " " + data.Name);
                    seen(end + 1) = data.Name; %#ok<AGROW>
                end
            end
            testCase.verifyEqual(unique(seen), ["ic", "k", "p", "p_mode"]);
            testCase.verifyEqual(string(get_param(testCase.Model, "DefaultParameterBehavior")), "Inlined");
            for name = ["ic", "k", "p"]
                value = getVariable(get_param(testCase.Model, "ModelWorkspace"), name);
                testCase.verifyNotEqual(string(value.CoderInfo.StorageClass), "Auto", name + " would be inlined");
            end
            workspace = get_param(testCase.Model, "ModelWorkspace");
            [p, ic, ~, k] = models.firstFlightSetup();
            testCase.verifyEqual(getVariable(workspace, "p").Value, models.tunable(p).Value);   % realmax in place of NaN and Inf (#354)
            testCase.verifyEqual(model_p(testCase.Model), p);
            testCase.verifyEqual(getVariable(workspace, "ic").Value, rmfield(ic, "rotor_telemetry"));
            testCase.verifyEqual(getVariable(workspace, "k").Value, k);
        end

        function tunableValuesAreFinite(testCase)
            % Code generation rejects a tunable structure with a NaN or Inf (#183).
            for cfg = {testCase.air(), testCase.attitude(), testCase.ground(), testCase.mission()}
                [~, ic, ~, k] = models.firstFlightSetup(cfg{1});
                for value = {models.tunableIc(ic).Value, k}
                    testCase.verifyTrue(testCase.finite(value{1}));
                end
            end
        end

        function everyValueExistsOnce(testCase)
            % D51: no field of k has a second copy in p, for a start on the ground and in the air.
            for cfg = {testCase.ground(), testCase.air(), testCase.mission()}
                [p, ~, ~, k] = models.firstFlightSetup(cfg{1});
                names = [string(fieldnames(k.gains))', string(fieldnames(k))'];
                testCase.verifyEmpty(intersect(testCase.fields(p), names));
                top = string(fieldnames(p))';   % and no field of p repeats one that lies deeper in p
                deeper = strings(1, 0);
                for name = top, deeper = [deeper, testCase.fields(p.(name))]; end %#ok<AGROW>
                testCase.verifyEmpty(intersect(top, deeper));
            end
        end

        function gainsOfTheCfgAreChecked(testCase)
            cfg = testCase.air();
            cfg.gains = struct("MC_ROLL_P", 6);
            [~, ~, ~, k] = models.loopSetup(cfg);
            expected = px4_default_gains().px4_default_gains;
            expected.MC_ROLL_P = 6;
            expected.MPC_THR_HOVER = x500_corrected().x500_corrected.MPC_THR_HOVER;
            testCase.verifyEqual(k.gains, expected);
            for bad = {struct("MC_ROLL_PP", 6), struct("MC_ROLL_P", [6 6]), struct("MC_ROLL_P", NaN), ...
                    struct("MC_ROLL_P", single(6)), 6, repmat(struct("MC_ROLL_P", 6), 1, 2)}
                cfg.gains = bad{1};
                testCase.verifyError(@() models.loopSetup(cfg), "loop:config");
            end
        end
    end
end
