classdef modelEquivalenceTest < matlab.unittest.TestCase
    % models/uav_first_flight.slx against tools/run_loop.m (issue #56). The committed model is the one simulated.
    % Criterion 1, as split by the Owner on 2026-12-21/22 after D1-D3, same time stamps (rows, and times within
    % 1e-12 s: Simulink computes the time of step k in its own way, run_loop as k*dt0):
    %   1a position <= 1e-6 m over the whole run;
    %   1b applied motor command <= 3e-7 rad/s until the first touchdown after takeoff (in_contact rises; it is true
    %      from step 0 on the ground);
    %   1c applied motor command <= 3e-3 rad/s from that touchdown on;
    %   1d every discrete event has the same value at every step (the gate for wiring errors).
    % Criterion 9 (external wrench, 2 s, no touchdown): position <= 1e-6 m, command <= 1e-9 rad/s, events as 1d.
    % Cause of 1b and 1c (D3): until #94 the compiled blocks computed norm() in ctrl as MATLAB Coder does (scaled sum of
    % squares), 1 ulp from MATLAB's norm: gap 2.25e-8 rad/s before the touchdown at 36.296 s, 2.87e-4 after
    % (tools/coder_norm_gap.m); 1b and 1c are 10x those gaps, rounded up to one significant digit. Since #94 ctrl uses
    % sqrt(sum(v .* v)), the same bits in both: gap 1.09e-10 before and 7.26e-7 after. What is left starts at 1.5535 s
    % (rotor rampup) as 1e-31 m/s in the north velocity, in the plant step; its expression is not isolated (it is not the
    % norm of frames.quatNormalize). The limits are unchanged. D2 (20 seeds of +-1 ulp on thrust_body every position step from
    % 15 s) gave at most 7.4e-6 rad/s. Measured with MATLAB R2025b on glnxa64 (x86_64, Intel Core i7-12700H).
    % Needs the project open (bus types from model_data.sldd).

    properties (Constant)
        Model = "uav_first_flight";
        % Rate crossings: Rate Transition block, source and destination sample time names in p. Every crossing is a
        % zero-order hold without delay; the delays run_loop has live in Unit Delays (DelayTable). The key says what crosses
        % (_prev: a delayed value) and to which rate group; the block has the plain name of the signal, see crossingBlock.
        Crossings = struct( ...
            "rt_x_k_g1", ["dt0", "dt1"], "rt_force_frd_n_prev_g1", ["dt0", "dt1"], ...
            "rt_torque_frd_nm_prev_g1", ["dt0", "dt1"], "rt_vehicle_attitude_g2", ["dt1", "dt2"], ...
            "rt_vehicle_local_position_g3", ["dt1", "dt3"], "rt_vehicle_angular_velocity_g3", ["dt1", "dt3"], ...
            "rt_vehicle_acceleration_g3", ["dt1", "dt3"], "rt_thrust_sp_prev_g3", ["dt1", "dt3"], ...
            "rt_vehicle_attitude_g3", ["dt1", "dt3"], "rt_unallocated_thrust_prev_g3", ["dt1", "dt3"], ...
            "rt_wind_ned_m_s_g0", ["dt1", "dt0"], ...
            "rt_actuator_outputs_prev_g0", ["dt1", "dt0"], "rt_rates_sp_g1", ["dt2", "dt1"], ...
            "rt_vehicle_attitude_setpoint_g2", ["dt3", "dt2"], "rt_vehicle_attitude_setpoint_g1", ["dt3", "dt1"], ...
            "rt_actuator_armed_g1", ["dt3", "dt1"], "rt_vehicle_land_detected_prev_g1", ["dt3", "dt1"]);
        % Where each crossing sits: on every page that receives the signal at another rate, right after its input port. A signal
        % that two pages of one rate read crosses once on each, with the same settings.
        CrossingScope = struct( ...
            "rt_x_k_g1", "vehicle/g1", "rt_force_frd_n_prev_g1", "vehicle/g1", ...
            "rt_torque_frd_nm_prev_g1", "vehicle/g1", "rt_vehicle_attitude_g2", "flight_stack/g2", ...
            "rt_vehicle_local_position_g3", ["flight_stack/mode_and_mission", "flight_stack/position_loop"], ...
            "rt_vehicle_angular_velocity_g3", "flight_stack/mode_and_mission", ...
            "rt_vehicle_acceleration_g3", "flight_stack/mode_and_mission", "rt_thrust_sp_prev_g3", "flight_stack/mode_and_mission", ...
            "rt_vehicle_attitude_g3", "flight_stack/mode_and_mission", "rt_unallocated_thrust_prev_g3", "flight_stack/mode_and_mission", ...
            "rt_wind_ned_m_s_g0", "vehicle/g0", ...
            "rt_actuator_outputs_prev_g0", "vehicle/g0", "rt_rates_sp_g1", "flight_stack/rate_loop", ...
            "rt_vehicle_attitude_setpoint_g2", "flight_stack/g2", "rt_vehicle_attitude_setpoint_g1", "flight_stack/rate_loop", ...
            "rt_actuator_armed_g1", ["flight_stack/rate_loop", "flight_stack/allocation_and_output"], ...
            "rt_vehicle_land_detected_prev_g1", "flight_stack/rate_loop");
        % Unit Delays: block, initial condition, sample time, block that computes the input, blocks that read the output
        % (sorted; Rate Transitions and subsystem ports in between are passed through), port numbers included.
        DelayTable = [ ...
            "vehicle/g0/x_delay", "ic.x0", "p.dt0", "vehicle/g0/rigid_body/1", ...
            "vehicle/g0/air_density/1 vehicle/g0/rigid_body/1 vehicle/g0/rotor_environment_step/1 vehicle/g1/truth_publisher/1 " ...
            + "vehicle/g1/wind/1"; ...
            "vehicle/g0/force_delay", "ic.force", "p.dt0", "vehicle/g0/wrench_sum/1", "vehicle/g1/truth_publisher/2"; ...
            "vehicle/g0/torque_delay", "ic.torque", "p.dt0", "vehicle/g0/wrench_sum/2", "vehicle/g1/truth_publisher/3"; ...
            "vehicle/g0/rotor_group/rotor_speed_delay", "ic.rotor_speed", "p.dt0", "vehicle/g0/rotor_group/motor_mechanical/1", ...
            "vehicle/g0/rotor_group/esc/1"; ...
            "vehicle/g0/rotor_group/rotor_speed_delay_motor_electrical", "ic.rotor_speed", "p.dt0", "vehicle/g0/rotor_group/motor_mechanical/1", ...
            "vehicle/g0/rotor_group/motor_electrical/3"; ...
            "vehicle/g0/rotor_group/rotor_torque_delay", "ic.rotor_torque", "p.dt0", "vehicle/g0/rotor_group/propeller_aero/2", ...
            "vehicle/g0/rotor_group/motor_mechanical/3"; ...
            "vehicle/g0/battery_current_delay", "ic.battery_current_total_a", "p.dt0", "vehicle/g0/battery_current_sum/1", ...
            "vehicle/g0/battery/1"; ...
            "flight_stack/g1/cmd_delay", "ic.actuator_outputs", "p.dt1", "flight_stack/g1/output_stage/2", ...
            "vehicle/g0/rotor_group/command_link/1"; ...
            "flight_stack/g1/sat_pos_delay", "ic.sat_pos", "p.dt1", "flight_stack/g1/control_allocator/3", ...
            "flight_stack/g1/mc_rate_control/6"; ...
            "flight_stack/g1/sat_neg_delay", "ic.sat_neg", "p.dt1", "flight_stack/g1/control_allocator/4", ...
            "flight_stack/g1/mc_rate_control/7"; ...
            "flight_stack/g1/thrust_delay", "ic.thrust_g1", "p.dt1", "flight_stack/g1/mc_rate_control/2", ...
            "flight_stack/g3/hover_thrust_estimator/4 flight_stack/g3/land_detector/7"; ...
            "flight_stack/g1/unallocated_thrust_delay", "zeros(3, 1)", "p.dt1", "flight_stack/g1/control_allocator/6", ...
            "flight_stack/g3/hover_thrust_estimator/5"; ...
            "flight_stack/g3/land_delay", "ic.land_detected", "p.dt3", "flight_stack/g3/land_detector/1", ...
            "flight_stack/g1/mc_rate_control/5 flight_stack/g3/flight_sequencer/2 flight_stack/g3/hover_thrust_estimator/6 " ...
            + "flight_stack/g3/mc_pos_control/8 flight_stack/g3/takeoff/4"];
        % The readable structure (ADR-0006 D43, D44, D46, D76): every MATLAB Function block and its place.
        Functions = ["scenario/g0/external_wrench_events", "scenario/g1/wind_noise", ...
            "vehicle/g1/wind/steady/wind_step", "vehicle/g1/wind/dryden/wind_step", ...
            "vehicle/g0/body_aero/none/body_aero_step", "vehicle/g0/body_aero/quadraticDrag/body_aero_step", ...
            "vehicle/g0/air_density/isaSeaLevel/air_density_step", "vehicle/g0/air_density/isaAltitude/air_density_step", ...
            "vehicle/g0/rotor_environment_step", "vehicle/g0/battery_current_sum", ...
            "vehicle/g0/battery/idealSource/battery_step", "vehicle/g0/battery/rint/battery_step", ...
            "vehicle/g0/battery/thevenin/battery_step", ...
            "vehicle/g0/rotor_group/command_link", ...
            "vehicle/g0/rotor_group/esc/passThrough/esc_step", "vehicle/g0/rotor_group/esc/governor/esc_step", ...
            "vehicle/g0/rotor_group/motor_electrical/gzLag/motor_electrical_step", ...
            "vehicle/g0/rotor_group/motor_electrical/dcMotor/motor_electrical_step", ...
            "vehicle/g0/rotor_group/motor_mechanical/gzLag/motor_mechanical_step", ...
            "vehicle/g0/rotor_group/motor_mechanical/dcMotor/motor_mechanical_step", ...
            "vehicle/g0/rotor_group/propeller_aero/gzHover/propeller_aero_step", ...
            "vehicle/g0/rotor_group/propeller_aero/gzFull/propeller_aero_step", ...
            "vehicle/g0/rotor_group/propeller_aero/bemt/propeller_aero_step", ...
            "vehicle/g0/rotor_group/propeller_aero/advanceRatioTable/propeller_aero_step", ...
            "vehicle/g0/rotor_group/ground_effect", "vehicle/g0/rotor_group/vortex_ring", ...
            "vehicle/g0/rotor_group/imbalance", ...
            "vehicle/g0/rotor_group/hub_wrench/reactionOnly/hub_wrench_step", ...
            "vehicle/g0/rotor_group/hub_wrench/momentum/hub_wrench_step", ...
            "vehicle/g0/rotor_group/telemetry", "vehicle/g0/wrench_sum", ...
            "vehicle/g0/esc_status/none/esc_status_step", "vehicle/g0/esc_status/can/esc_status_step", ...
            "vehicle/g0/rigid_body", "vehicle/g1/truth_publisher", "flight_stack/g1/estimator", ...
            "flight_stack/g1/mc_rate_control", ...
            "flight_stack/g1/control_allocator/disabled/control_allocator_step", ...
            "flight_stack/g1/control_allocator/rollPitch/control_allocator_step", ...
            "flight_stack/g1/control_allocator/rollPitchYaw/control_allocator_step", "flight_stack/g1/output_stage", ...
            "flight_stack/g2/mc_att_control", "flight_stack/g3/flight_sequencer", "flight_stack/g3/takeoff", ...
            "flight_stack/g3/hover_thrust_estimator", "flight_stack/g3/mc_pos_control", "flight_stack/g3/land_detector"];
    end

    properties (TestParameter)
        % gain: 1 over the yaw effectiveness of a Python port (1.8035 and 1.5952), 4 digits as printed
        motorTilt = struct("equal", struct("tilt", 3, "error", 0, "gain", "0.5545", "flown", 1), ...
            "unequal", struct("tilt", [3 2 3 1], "error", [0.5 0 0 0], "gain", "0.6269", "flown", 0.6));
        crossing = {'rt_x_k_g1', 'rt_force_frd_n_prev_g1', 'rt_torque_frd_nm_prev_g1', 'rt_vehicle_attitude_g2', ...
            'rt_vehicle_local_position_g3', 'rt_vehicle_angular_velocity_g3', 'rt_vehicle_acceleration_g3', ...
            'rt_thrust_sp_prev_g3', 'rt_vehicle_attitude_g3', 'rt_unallocated_thrust_prev_g3', 'rt_actuator_outputs_prev_g0', 'rt_rates_sp_g1', 'rt_vehicle_attitude_setpoint_g2', ...
            'rt_vehicle_attitude_setpoint_g1', 'rt_actuator_armed_g1', 'rt_vehicle_land_detected_prev_g1'};   % = fieldnames(Crossings)
    end

    properties
        Root
        Loop        % run_loop log, first flight 45 s
        LoopEvents  % its discrete events (second output of run_loop)
        Flight      % run_flight log, same cfg
        WallTime    % s, run_flight of the 45 s run, model load and compile from an empty cache folder included
    end

    methods (TestClassSetup)
        function setUp(testCase)
            testCase.Root = string(fileparts(fileparts(mfilename("fullpath"))));
            for folder = ["src", "tools", "tests", "config", "config/vehicle", "config/alloc", "config/ctrl", ...
                    "config/estimator", "config/profiles", "config/env", "config/power"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(testCase.Root, folder)));
            end
            testCase.addTeardown(@() modelEquivalenceTest.close());
            modelEquivalenceTest.close();
            cfg = runLoopGoldenTest.firstFlight();
            [testCase.Loop, testCase.LoopEvents] = sharedFlight.loop(cfg);
            [testCase.Flight, testCase.WallTime] = sharedFlight.model(cfg);
            cache = sharedFlight.cache();
            previous = Simulink.fileGenControl("getConfig");
            Simulink.fileGenControl("set", "CacheFolder", cache, "CodeGenFolder", cache);
            testCase.addTeardown(@() Simulink.fileGenControl("set", "CacheFolder", previous.CacheFolder, ...
                "CodeGenFolder", previous.CodeGenFolder));
            testCase.addTeardown(@() modelEquivalenceTest.close());   % before the folders change back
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

        function name = crossingBlock(key)
            name = regexprep(string(key), "(_prev)?_g\d$", "");
        end

        function port = maker(port)
            % The output port that makes the signal: where a line starts at a plain subsystem, the one that feeds its Outport;
            % where it starts at a named tag, the one that feeds the tag.
            block = string(get_param(port, "Parent"));
            if string(get_param(block, "BlockType")) == "From"
                to = find_system(get_param(block, "Parent"), "SearchDepth", 1, "LookUnderMasks", "graphical", ...
                    "MatchFilter", @Simulink.match.allVariants, "BlockType", "Goto", "GotoTag", get_param(block, "GotoTag"));
                assert(isscalar(to), "modelEquivalenceTest:maker", "%s has %d Gotos.", block, numel(to));
                port = modelEquivalenceTest.maker(get_param(get_param(get_param(to{1}, "PortHandles").Inport, "Line"), "SrcPortHandle"));
                return
            end
            if string(get_param(block, "BlockType")) ~= "SubSystem" || string(get_param(block, "SFBlockType")) ~= "NONE" ...
                    || string(get_param(block, "Variant")) == "on" || string(get_param(block, "TreatAsAtomicUnit")) == "on"
                return
            end
            out = find_system(block, "SearchDepth", 1, "LookUnderMasks", "graphical", "MatchFilter", @Simulink.match.allVariants, ...
                "BlockType", "Outport", "Port", string(get_param(port, "PortNumber")));
            assert(isscalar(out), "modelEquivalenceTest:maker", "%s/%d has %d Outports.", block, get_param(port, "PortNumber"), numel(out));
            inner = get_param(get_param(get_param(out{1}, "PortHandles").Inport, "Line"), "SrcPortHandle");
            port = modelEquivalenceTest.maker(inner);
        end

        function blocks = functions(model)
            % Paths of the MATLAB Function blocks, without the model name, those of the inactive variant choices included.
            blocks = string(find_system(model, "LookUnderMasks", "graphical", "MatchFilter", @Simulink.match.allVariants, ...
                "BlockType", "SubSystem", "SFBlockType", "MATLAB Function"));
            blocks = extractAfter(blocks, model + "/");
        end

        function blocks = subsystems(model)
            % Without the Variant Subsystems and their choices (tests/modelVariantTest.m).
            blocks = extractAfter(string(find_system(model, "MatchFilter", @Simulink.match.allVariants, ...
                "BlockType", "SubSystem", "SFBlockType", "NONE")), model + "/");
            slots = modelEquivalenceTest.variants(model);
            blocks = blocks(~arrayfun(@(b) any(startsWith(b + "/", slots + "/")), blocks));
        end

        function blocks = variants(model)
            blocks = extractAfter(string(find_system(model, "MatchFilter", @Simulink.match.allVariants, ...
                "BlockType", "SubSystem", "Variant", "on")), model + "/");
        end

        function names = readers(model, port)
            % Blocks that read an output port, through subsystem ports and Rate Transitions (the compiled model is not
            % needed): "block/input port".
            names = strings(1, 0);
            for dst = reshape(get_param(get_param(port, "Line"), "DstPortHandle"), 1, [])
                block = string(get_param(dst, "Parent"));
                type = string(get_param(block, "BlockType"));
                number = string(get_param(dst, "PortNumber"));
                next = [];
                if type == "Terminator"
                    continue   % an output that is only logged
                end
                if type == "RateTransition"
                    next = get_param(block, "PortHandles").Outport;
                elseif type == "Goto"   % a named tag in place of a long line back
                    assert(string(get_param(block, "TagVisibility")) == "local", "modelEquivalenceTest:tag", "%s is not local.", block);
                    from = find_system(get_param(block, "Parent"), "SearchDepth", 1, "LookUnderMasks", "graphical", ...
                        "MatchFilter", @Simulink.match.allVariants, "BlockType", "From", "GotoTag", get_param(block, "GotoTag"));
                    next = cellfun(@(b) get_param(b, "PortHandles").Outport, reshape(from, 1, []));
                elseif type == "Outport"
                    parent = string(get_param(block, "Parent"));
                    if string(get_param(block, "IsBusElementPort")) == "on" && endsWith(string(get_param(block, "PortName")), "_data")
                        ports = get_param(parent, "PortHandles");   % its only destinations are the pages that observe
                        to = get_param(get_param(ports.Outport(str2double(get_param(block, "Port"))), "Line"), "DstPortHandle");
                        to = string(get_param(to, "Parent"));
                        assert(all(ismember(to, model + ["/monitor", "/flight_analysis"])), "modelEquivalenceTest:data", ...
                            "%s goes to %s.", block, strjoin(to));
                        continue   % an element of a <top level>_data bus to the page monitor: observation only
                    end
                    ports = get_param(parent, "PortHandles");
                    next = ports.Outport(str2double(get_param(block, "Port")));
                    if string(get_param(block, "IsBusElementPort")) == "on" && string(get_param(block, "Element")) ~= ""
                        next = modelEquivalenceTest.elementPorts(next, string(get_param(block, "Element")));
                    end
                elseif type == "SubSystem" && string(get_param(block, "SFBlockType")) == "NONE" ...
                        && string(get_param(block, "Variant")) == "off"   % a Variant Subsystem reads like one block
                    in = find_system(block, "MatchFilter", @Simulink.match.allVariants, "SearchDepth", 1, ...
                        "BlockType", "Inport", "Port", number);
                    next = cellfun(@(b) get_param(b, "PortHandles").Outport, reshape(in, 1, []));
                end
                if isempty(next)
                    names(end + 1) = modelEquivalenceTest.portName(model, dst); %#ok<AGROW>
                else
                    for out = next
                        names = [names, modelEquivalenceTest.readers(model, out)]; %#ok<AGROW>
                    end
                end
            end
        end

        function next = elementPorts(port, element)
            % Output ports of the In Bus Element blocks that take one element of the bus at port, in the subsystems it leads to.
            next = [];
            for dst = reshape(get_param(get_param(port, "Line"), "DstPortHandle"), 1, [])
                into = string(get_param(dst, "Parent"));
                in = find_system(into, "MatchFilter", @Simulink.match.allVariants, "SearchDepth", 1, ...
                    "BlockType", "Inport", "Port", string(get_param(dst, "PortNumber")));
                assert(~isempty(in) && all(string(get_param(in, "Element")) ~= ""), "modelEquivalenceTest:bus", "%s reads the whole bus.", into);
                in = in(string(get_param(in, "Element")) == element);
                next = [next, cellfun(@(b) get_param(b, "PortHandles").Outport, reshape(in, 1, []))]; %#ok<AGROW>
            end
        end

        function verifySplit(testCase, name, a, ev, b, landing, limits)
            % Criteria 1a-1c (and 9) of the header; the events of 1d are checked by the callers. landing: the run
            % has a touchdown after takeoff; limits: command limits before and after it, rad/s.
            testCase.assertSize(b.state, size(a.state), "same number of 4 kHz rows");
            for x = {a.state(:, 1:3), a.motor_cmd_rad_s, a.time_s, b.state(:, 1:3), b.motor_cmd_rad_s, b.time_s}
                testCase.assertTrue(all(isfinite(x{1}), "all"), "finite position, command and time");
            end
            [dp, dc, dt] = modelEquivalenceTest.differences(a, b);
            k = modelEquivalenceTest.touchdown(a, ev);
            testCase.assertEqual(isfinite(k), landing, "touchdown after takeoff");
            before = 1:numel(a.time_s) < k;
            testCase.log(1, modelEquivalenceTest.report(name, a, dp, dc, dt) + sprintf( ...
                "; touchdown %s, command gap before %.3g, after %.3g rad/s", ...
                modelEquivalenceTest.firstTime(a.time_s, 1:numel(a.time_s) >= k, 0.5), max([0; dc(before)]), ...
                max([0; dc(~before)])));
            testCase.verifyLessThanOrEqual(dt, 1e-12, "same time stamps");
            testCase.verifyLessThanOrEqual(max(dp), 1e-6, "1a position, m");
            testCase.verifyLessThanOrEqual(max([0; dc(before)]), limits(1), "applied motor command before touchdown (1b, 9), rad/s");
            testCase.verifyLessThanOrEqual(max([0; dc(~before)]), limits(2), "applied motor command after touchdown (1c, 9), rad/s");
        end

        function k = touchdown(a, ev)
            % Row of the first touchdown after takeoff: in_contact rises once the sequencer has taken off; Inf if none.
            k = find(diff(a.in_contact) > 0 & ev.sequence_taken_off(1:end - 1), 1) + 1;
            if isempty(k)
                k = Inf;
            end
        end

        function [dp, dc, dt] = differences(a, b)
            dp = max(abs(a.state(:, 1:3) - b.state(:, 1:3)), [], 2);
            dc = max(abs(a.motor_cmd_rad_s - b.motor_cmd_rad_s), [], 2);
            dt = max(abs(a.time_s - b.time_s));
        end

        function e = loopEvents(a, ev)
            % The discrete events of run_loop, one row per 4 kHz step (Owner decision D1 of 2026-12-21). The phase
            % of the flight sequence is its trajectory setpoint (position and velocity).
            e = struct("in_contact", a.in_contact, "armed", a.armed, "ground_contact", a.ground_contact, ...
                "maybe_landed", a.maybe_landed, "landed", a.landed, "takeoff_state", double(a.takeoff_state), ...
                "rate_landed", ev.rate_landed, "sequence_setpoint", ev.sequence_setpoint, ...
                "sequence_taken_off", ev.sequence_taken_off, "sequence_disarmed", ev.sequence_disarmed);
        end

        function e = modelEvents(b, n, dt0)
            % The same events from the model's logged signals, held between samples (the value a reader sees at
            % step k is the latest sample at or before k * dt0).
            s = b.signals;
            hold = @(tt, v) modelEquivalenceTest.holdSteps(tt, v, n, dt0);
            e = struct("in_contact", hold(s.in_contact, s.in_contact.Data), ...
                "armed", hold(s.actuator_armed, s.actuator_armed.armed), ...
                "ground_contact", hold(s.vehicle_land_detected, s.vehicle_land_detected.ground_contact), ...
                "maybe_landed", hold(s.vehicle_land_detected, s.vehicle_land_detected.maybe_landed), ...
                "landed", hold(s.vehicle_land_detected, s.vehicle_land_detected.landed), ...
                "takeoff_state", double(hold(s.takeoff_status, s.takeoff_status.takeoff_state)), ...
                "rate_landed", hold(s.rate_landed, s.rate_landed.Data), ...
                "sequence_setpoint", hold(s.trajectory_setpoint, [s.trajectory_setpoint.position, ...
                s.trajectory_setpoint.velocity]), ...
                "sequence_taken_off", hold(s.sequence_taken_off, s.sequence_taken_off.Data), ...
                "sequence_disarmed", hold(s.sequence_disarmed, s.sequence_disarmed.Data));
        end

        function y = holdSteps(tt, v, n, dt0)
            time = seconds(tt.Time);
            k = round(time / dt0);   % step index of every sample (0-based)
            assert(k(1) == 0 && all(diff(k) > 0), "samples from step 0 in order");
            assert(max(abs(time - k * dt0)) <= 1e-9, "samples on the 4 kHz grid");
            assert(k(end) < n && k(end) + (k(end) - k(end - 1)) >= n, "samples up to the end of the run");
            idx = zeros(n, 1);
            idx(k + 1) = 1:numel(k);
            idx = cummax(idx);
            y = v(idx, :);
        end

        function text = verifyEvents(testCase, ea, eb, t)
            % Every event switches on the same step index over the whole run (criterion 1d).
            text = strings(0, 1);
            for name = string(fieldnames(ea))'
                sa = modelEquivalenceTest.switches(ea.(name));
                sb = modelEquivalenceTest.switches(eb.(name));
                testCase.verifyEqual(sb, sa, "switch steps of " + name);
                testCase.verifyEqual(eb.(name), ea.(name), "values of " + name + " at every step");
                times = sprintf("%.4f ", t(sa + 1));
                text(end + 1) = sprintf("%s: %d switches (%s)", name, numel(sa), strtrim(times)); %#ok<AGROW>
            end
            testCase.log(1, join(text, newline));
        end

        function k = switches(x)
            % Steps after which a row differs from the next (NaN equal to NaN).
            same = x(1:end - 1, :) == x(2:end, :) | (isnan(x(1:end - 1, :)) & isnan(x(2:end, :)));
            k = find(~all(same, 2));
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
            % Criteria 1a-1c; 1d is discreteEventsSwitchOnTheSameStep.
            modelEquivalenceTest.verifySplit(testCase, "first flight 45 s", testCase.Loop, testCase.LoopEvents, ...
                testCase.Flight, true, [3e-7, 3e-3]);
        end

        function discreteEventsSwitchOnTheSameStep(testCase)
            a = testCase.Loop;
            ea = modelEquivalenceTest.loopEvents(a, testCase.LoopEvents);
            eb = modelEquivalenceTest.modelEvents(testCase.Flight, numel(a.time_s), a.time_s(2));
            modelEquivalenceTest.verifyEvents(testCase, ea, eb, a.time_s);
        end

        function modelMatchesRunLoopWithExternalWrench(testCase)
            % Criterion 9: position 1e-6 m, command 1e-9 rad/s over the whole run, events as 1d.
            cfg = runLoopGoldenTest.externalWrench();
            [a, ev] = run_loop(cfg);
            b = run_flight(cfg);
            modelEquivalenceTest.verifySplit(testCase, "external wrench 2 s", a, ev, b, false, [1e-9, 1e-9]);
            modelEquivalenceTest.verifyEvents(testCase, modelEquivalenceTest.loopEvents(a, ev), ...
                modelEquivalenceTest.modelEvents(b, numel(a.time_s), a.time_s(2)), a.time_s);
            cfg.external_wrench = struct("force_frd_n", zeros(3, 1), "torque_frd_nm", zeros(3, 1));
            base = run_loop(cfg);
            testCase.verifyGreaterThan(max(abs(base.state(:, 1:13) - b.state(:, 1:13)), [], "all"), 1e-6, ...
                "the external wrench changes the run");
        end

        function modelMatchesRunLoopWithTiltedMotors(testCase, motorTilt)
            % Issue #359: position step in the air, 1 s, with the limits of the same flight in modelVariantTest. The unequal
            % angles come with a mounting error, which only the plant gets.
            cfg = modelVariantTest.moving();
            base = run_loop(cfg);
            cfg.motor_tilt_deg = motorTilt.tilt;
            cfg.motor_tilt_error_deg = motorTilt.error;
            cfg.gains = struct("MC_YAWRATE_K", motorTilt.flown);
            [a, ev] = run_loop(cfg);
            text = evalc("b = run_flight(cfg);");
            modelEquivalenceTest.verifySplit(testCase, "tilted motors 1 s", a, ev, b, false, [3e-7, 3e-7]);
            modelEquivalenceTest.verifyEvents(testCase, modelEquivalenceTest.loopEvents(a, ev), ...
                modelEquivalenceTest.modelEvents(b, numel(a.time_s), a.time_s(2)), a.time_s);
            testCase.verifyGreaterThan(max(abs(a.rotor_speed_rad_s - base.rotor_speed_rad_s), [], "all"), 0.1, "the tilt acts");
            testCase.verifyEqual(b.motor_tilt_deg, motorTilt.tilt .* ones(1, 4));
            testCase.verifyEqual(b.motor_tilt_error_deg, motorTilt.error .* ones(1, 4));
            p = models.loopSetup(cfg);
            testCase.verifyEqual(b.p_rotor, p.rotor);
            testCase.verifySubstring(text, "suggested MC_YAWRATE_K = " + motorTilt.gain + " (1 without tilt), this flight uses " + motorTilt.flown + ".");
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
            lines = find_system(model, "LookUnderMasks", "graphical", "MatchFilter", @Simulink.match.allVariants, ...
                "FindAll", "on", "Type", "line");
            hidden = model + "/" + modelEquivalenceTest.functions(model);   % lines inside a MATLAB Function block
            lines = lines(arrayfun(@(h) ~ismember(string(get_param(h, "Parent")), hidden), lines));
            crossings = strings(0, 1);
            rates = [];
            for line = reshape(lines, 1, [])
                if get_param(line, "LineParent") ~= -1
                    continue   % a branch: its trunk line lists every destination
                end
                % Both ends of every line run at one rate (a constant source may feed any rate); a rate change
                % happens only inside a Rate Transition block.
                src = get_param(line, "SrcPortHandle");
                ts = get_param(src, "CompiledSampleTime");
                if iscell(ts)   % a bus with signals of several rates: only a top-level block may read it, each element is checked inside
                    for dst = reshape(get_param(line, "DstPortHandle"), 1, [])
                        testCase.verifyTrue(ismember(string(get_param(dst, "Parent")), model + ["/vehicle", "/flight_stack", "/monitor", "/monitor/signals"]), ...
                            "multirate bus outside the top level");
                    end
                    continue
                end
                for dst = reshape(get_param(line, "DstPortHandle"), 1, [])
                    td = get_param(dst, "CompiledSampleTime");
                    if ~(isequal(ts, td) || isinf(ts(1)))
                        crossings(end + 1) = modelEquivalenceTest.portName(model, src) + " -> " ...
                            + modelEquivalenceTest.portName(model, dst); %#ok<AGROW>
                    end
                end
            end
            testCase.verifyEmpty(crossings, "lines whose two ends run at different rates");
            p = models.firstFlightSetup();
            for block = modelEquivalenceTest.functions(model)'
                ts = get_param(model + "/" + block, "CompiledSampleTime");
                if startsWith(block, "monitor/")   % the two readout blocks observe at 40 ms
                    testCase.verifyEqual(ts(1), 2 * p.dt3, "AbsTol", 1e-15, block);
                    continue
                end
                group = extractBetween(models.pagePath(block, "table") + "/", "/g", "/");
                testCase.verifyEqual(ts(1), p.("dt" + group(1)), "AbsTol", 1e-15, block + " runs at the rate of its group");
            end
            rt = string(find_system(model, "MatchFilter", @Simulink.match.allVariants, "BlockType", "RateTransition"));
            names = string(fieldnames(modelEquivalenceTest.Crossings));
            testCase.verifyEqual(sort(string(fieldnames(modelEquivalenceTest.CrossingScope))), sort(names), "one place row per crossing");
            places = strings(0, 1);
            keys = strings(0, 1);   % the row of the table for each place: two crossings of one signal have blocks of the same name
            for name = names'
                at = models.pagePath(modelEquivalenceTest.CrossingScope.(name)') + "/" + modelEquivalenceTest.crossingBlock(name);
                places = [places; at]; keys = [keys; repmat(name, numel(at), 1)]; %#ok<AGROW>
            end
            shown = startsWith(rt, model + "/monitor/");   % the display takes its copies at 40 ms, from any rate
            for block = rt(shown)', testCase.verifyEqual(string(get_param(block, "OutPortSampleTime")), "2 * p.dt3", block); end
            rt = rt(~shown);
            testCase.assertEqual(sort(extractAfter(rt, model + "/")), sort(places), ...
                "one Rate Transition per crossing and place of the table");
            for block = rt'
                ports = get_param(block, "PortHandles");
                rates = modelEquivalenceTest.Crossings.(keys(places == extractAfter(block, model + "/")));
                source = get_param(get_param(ports.Inport(1), "Line"), "SrcBlockHandle");
                testCase.verifyEqual(string(get_param(source, "BlockType")), "Inport", block + " sits at the receiving input port");
                actual = [get_param(ports.Inport(1), "CompiledSampleTime"); get_param(ports.Outport(1), "CompiledSampleTime")];
                testCase.verifyEqual(actual(:, 1)', [p.(rates(1)), p.(rates(2))], "AbsTol", 1e-15, block + " from -> to");
            end
        end

        function rateCrossingHasNoDelay(testCase, crossing)
            % Block-level timing of one crossing: with the model's settings, the destination reads at each of its hits
            % the source value of the latest source hit at or before it (zero-order hold, no added delay).
            model = modelEquivalenceTest.Model;
            load_system(testCase.file());
            places = models.pagePath(model + "/" + modelEquivalenceTest.CrossingScope.(crossing) + "/" + modelEquivalenceTest.crossingBlock(crossing));
            block = places(1);
            for other = places(2:end)   % the probe below holds for every place: all their parameters are the same
                for name = string(fieldnames(get_param(block, "DialogParameters")))'
                    testCase.verifyEqual(get_param(other, name), get_param(block, name), other + " " + name);
                end
            end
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
            delays = string(find_system(model, "MatchFilter", @Simulink.match.allVariants, "BlockType", "UnitDelay"));
            testCase.verifyEqual(sort(extractAfter(delays, model + "/")), sort(models.pagePath(modelEquivalenceTest.DelayTable(:, 1))));
            for k = 1:size(modelEquivalenceTest.DelayTable, 1)
                row = models.pagePath(modelEquivalenceTest.DelayTable(k, :));
                block = model + "/" + row(1);
                testCase.verifyEqual(string(get_param(block, "InitialCondition")), row(2), block);
                testCase.verifyEqual(string(get_param(block, "SampleTime")), row(3), block);
                ports = get_param(block, "PortHandles");
                in = get_param(get_param(ports.Inport(1), "Line"), "SrcPortHandle");
                testCase.verifyEqual(modelEquivalenceTest.portName(model, modelEquivalenceTest.maker(in)), row(4), block + " input");
                names = modelEquivalenceTest.readers(model, ports.Outport(1));
                testCase.verifyEqual(strjoin(sort(names), " "), strjoin(sort(split(row(5))), " "), block + " readers");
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
            applied = s.actuator_outputs_prev_g0.output(:, 1);
            testCase.verifyEqual(first(s.actuator_outputs_prev_g0, applied ~= applied(1)), armed + p.dt1, "AbsTol", 1e-9, ...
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

        function modelRunTimeIsLogged(testCase)
            [~, host] = system("hostname");
            testCase.log(1, sprintf("run_flight 45 s on %s: %.1f s wall clock, compile included (sim alone %.1f s)", ...
                strtrim(host), testCase.WallTime, testCase.Flight.sim_time_s));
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

        function escStatusIsTheDelayedTelemetry(testCase)
            % The 45 s flight at level can: every publication holds the telemetry and the voltage of one 20 ms sample, 2 ms later (#343).
            s = testCase.Flight.signals;
            t = round(seconds(s.esc_status.Time) / 0.00025);   % in steps of 0.25 ms
            testCase.assertEqual(t, (0:8:8 * (height(s.esc_status) - 1))', "logged every 2 ms");
            testCase.assertEqual(t(end), size(testCase.Flight.state, 1) - 1, "to the end of the flight");
            published = floor((t - 8) / 80) + 1;   % 0 before the first one, at 2 ms
            testCase.verifyEqual(s.esc_status.counter, uint16(published));
            testCase.verifyEqual(s.esc_status.timestamp, uint64((published > 0) .* ((published - 1) * 80 + 8) * 250));
            on = published > 0;
            row = (published(on) - 1) * 80 + 1;   % row of the sample in the 4 kHz signals
            esc = s.esc_status.esc;
            testCase.assertSize(esc.esc_rpm, [numel(t), 12]);
            telemetry = s.rotor_telemetry;
            testCase.verifyEqual(esc.esc_rpm(on, 1:4), int32(round(telemetry.rotor_speed_rad_s(row, 1:4) * 30 / pi)));
            testCase.verifyEqual(esc.esc_current(on, 1:4), telemetry.battery_current_a(row, 1:4));
            testCase.verifyEqual(esc.motor_temperature(on, 1:4), int16(round(telemetry.winding_temperature_degc(row, 1:4))));
            testCase.verifyEqual(esc.esc_voltage(on, 1:4), repmat(s.power_bus.bus_voltage_v(row), 1, 4));
            testCase.verifyEqual(esc.timestamp(on, 1:4), repmat(s.esc_status.timestamp(on), 1, 4));
            testCase.verifyEqual(s.esc_status.esc_online_flags, uint16(15 * on));
            testCase.verifyGreaterThan(numel(unique(esc.esc_rpm(on, 1))), 100, "the speed changes in this flight");
            for name = ["esc_rpm", "esc_current", "motor_temperature", "esc_voltage", "timestamp"]
                testCase.verifyFalse(any(esc.(name)(:, 5:12), "all"), name + " of unused slots");
                testCase.verifyFalse(any(esc.(name)(~on, :), "all"), name + " before the first publication");
            end
        end

        function escStatusOffChangesNothingElse(testCase)
            % Level none reports nothing, and every other signal stays bit for bit the same (#343).
            cfg = runLoopGoldenTest.externalWrench();
            can = run_flight(cfg);
            cfg.levels = struct("esc_status", propulsion.EscStatusModel.none);
            none = run_flight(cfg);
            testCase.verifyGreaterThan(can.signals.esc_status.counter(end), 0);
            testCase.verifyFalse(any(none.signals.esc_status.counter));
            testCase.verifyFalse(any(none.signals.esc_status.esc.esc_rpm, "all"));
            testCase.verifyFalse(any(none.signals.esc_status.esc_online_flags));
            testCase.verifyEqual(rmfield(none.signals, "esc_status"), rmfield(can.signals, "esc_status"));
            testCase.verifyEqual(none.state, can.state);
        end

        function rotorParametersAndBusesWork(testCase)
            % p_rotor(i) 3-vector fields reach the blocks and the RotorWrench bus carries 3x12 columns: the logged
            % rotor wrench summed in MATLAB with p_rotor gives the logged block wrench, and the hub positions matter.
            s = testCase.Flight.signals;
            [p, ~, ~, k] = models.firstFlightSetup();
            testCase.verifySize(p.rotor(1).position_frd_m, [3 1]);
            testCase.verifySize(p.rotor(1).axis_frd, [3 1]);
            testCase.verifySize(s.rotor_wrench.force_frd_n, [height(s.rotor_wrench), 36]);
            row = find(seconds(s.x_k.Time) >= 20, 1);   % in flight, moving north
            wrench = struct("force_frd_n", reshape(s.rotor_wrench.force_frd_n(row, :), 3, 12), ...
                "moment_frd_nm", reshape(s.rotor_wrench.moment_frd_nm(row, :), 3, 12));
            testCase.verifyTrue(all(isnan(wrench.force_frd_n(:, 5:12)), "all"), "unused force columns NaN");
            testCase.verifyTrue(all(isnan(wrench.moment_frd_nm(:, 5:12)), "all"), "unused moment columns NaN");
            noDrag = struct("force_frd_n", zeros(3, 1), "torque_frd_nm", zeros(3, 1));   % body_aero level none
            [force, torque] = plant.wrenchSum(wrench, p.rotor, noDrag, k.external_wrench);
            testCase.verifyEqual(force, s.force_frd_n.Data(row, :)', "AbsTol", 1e-12);
            testCase.verifyEqual(torque, s.torque_frd_nm.Data(row, :)', "AbsTol", 1e-12);
            moved = p.rotor;
            for i = 1:numel(moved)
                moved(i).position_frd_m = zeros(3, 1);
            end
            [~, torqueAtOrigin] = plant.wrenchSum(wrench, moved, noDrag, k.external_wrench);
            testCase.verifyGreaterThan(max(abs(torqueAtOrigin - torque)), 1e-6, "hub positions change the torque");
            testCase.verifyEqual(size(s.actuator_outputs_prev_g0.output, 2), 16, "actuator_outputs 16 to 12 slots");
        end

        function everyFunctionCompiles(testCase)
            % The model compiles every function its blocks call (simulation code of the MATLAB Function blocks),
            % ctrl.rateControlResetIntegral included (it has no codegen test of its own).
            model = modelEquivalenceTest.Model;
            load_system(testCase.file());
            set_param(model, "SimulationCommand", "update");
            scripts = string({sfroot().find("-isa", "Stateflow.EMChart").Script});
            scripts = strjoin(scripts(contains(string({sfroot().find("-isa", "Stateflow.EMChart").Path}), model + "/")));
            % A block may call its function through a step function of src/ (such as models.rateControlStep), so the code of
            % the functions that a block calls directly counts too: one level, without comments.
            scripts = regexprep(scripts, "%[^\n]*", "");
            called = unique(string(regexp(scripts, "(?<![\w.])(?:alloc|ctrl|estimator|models|plant|propulsion)\.\w+(?=\()", "match")));
            for name = called
                code = readlines(fullfile(testCase.Root, "src", "+" + replace(name, ".", filesep) + ".m"));
                scripts = scripts + newline + join(regexprep(code, "%.*$", ""), newline);
            end
            for name = ["plant.airDensity", "env.airDensity", "plant.rotorEnvironment", "propulsion.commandLinkStep", "propulsion.escStep", ...
                    "propulsion.motorElectricalStep", "propulsion.motorMechanicalStep", "propulsion.propellerStep", ...
                    "propulsion.groundEffectStep", "propulsion.vortexRingStep", "propulsion.imbalanceStep", ...
                    "propulsion.hubWrench", "propulsion.escStatusStep", "plant.wrenchSum", "plant.rk4Step", ...
                    "plant.contactWrench", "plant.rigidBodyDerivative", "plant.truthTopics", "plant.truthBuses", ...
                    "estimator.truthToEstimate", ...
                    "ctrl.rateControlResetIntegral", "ctrl.rateControl", "alloc.allocate", "alloc.allocateAirmode", ...
                    "alloc.motorOutput", "alloc.saturationState", ...
                    "ctrl.saturationFlags", "ctrl.attitudeControl", "ctrl.flightSequencer", "ctrl.takeoffStep", ...
                    "ctrl.positionControl", "ctrl.landDetector"]
                testCase.verifyTrue(contains(scripts, name + "("), name);
            end
            % One physical step per block: each rotor block calls one function, its own (telemetry only packs the bus).
            stages = struct("command_link", ["commandLinkStepInit", "commandLinkStep"], ...   % and the start of its state
                "esc", "escStep", "motor_electrical", "motorElectricalStep", "motor_mechanical", ...
                "motorMechanicalStep", "propeller_aero", "propellerStep", ...
                "ground_effect", "groundEffectStep", "vortex_ring", "vortexRingStep", "imbalance", "imbalanceStep", ...
                "hub_wrench", "hubWrench", "telemetry", "rotorTelemetry");
            for block = string(fieldnames(stages))'
                paths = modelEquivalenceTest.functions(model);
                paths = paths(startsWith(paths + "/", models.pagePath("vehicle/g0/rotor_group/") + block + "/"));   % one, or one per variant choice
                testCase.assertNotEmpty(paths, block);
                for path = paths'
                    chart = sfroot().find("-isa", "Stateflow.EMChart", "Path", char(model + "/" + path));
                    called = string(regexp(chart.Script, "(?<=propulsion\.)\w+(?=\()", "match"));
                    testCase.verifyEqual(reshape(called, 1, []), reshape(stages.(block), 1, []), path);
                end
            end
            code = join(regexprep(readlines(fullfile(testCase.Root, "src", "+propulsion", "rotorTelemetry.m")), "%.*$", ""), newline);
            testCase.verifyEmpty(regexp(code, "\w\.\w+\(", "once"), "rotorTelemetry calls no package function");
            % Disarmed at the start: the reset branch runs (the vehicle is disarmed for the first 0.5 s).
            testCase.verifyFalse(testCase.Flight.signals.actuator_armed.armed(1));
        end

        function modelIsLayered(testCase)
            % ADR-0006 D43, D46, D76: four top-level blocks, virtual rate groups, one block per physical step or PX4 module.
            model = modelEquivalenceTest.Model;
            load_system(testCase.file());
            top = string(find_system(model, "MatchFilter", @Simulink.match.allVariants, "SearchDepth", 1, "Type", "Block"));
            testCase.verifyEqual(sort(extractAfter(top, model + "/")), sort(["flight_stack"; "scenario"; "vehicle"; ...
                "monitor"; "flight_analysis"; "open_monitor"; "open_charts"; "settings"]));   % two pages that observe, two buttons, the dialog (#201)
            for page = ["monitor", "flight_analysis"]   % nothing in the loop can read them
                testCase.verifyEmpty(get_param(model + "/" + page, "PortHandles").Outport, page);
            end
            ports = get_param(model + "/settings", "PortHandles");   % a dialog only: no signal in or out, nothing inside
            testCase.verifyEmpty([ports.Inport, ports.Outport]);
            testCase.verifyNumElements(find_system(model + "/settings", "LookUnderMasks", "all"), 1);
            subsystems = modelEquivalenceTest.subsystems(model);
            testCase.verifyEqual(sort(subsystems), sort(models.pagePath(["scenario"; "scenario/g0"; "scenario/g1"; "vehicle"; "vehicle/g0"; ...
                "vehicle/g0/rotor_group"; "vehicle/g1"; "flight_stack"; "flight_stack/" + ["estimator"; "mode_and_mission"; ...
                "position_loop"; "attitude_loop"; "rate_loop"; "allocation_and_output"]; "monitor"; "monitor/signals"; "flight_analysis"; "settings"])));
            for block = subsystems'
                testCase.verifyEqual(string(get_param(model + "/" + block, "TreatAsAtomicUnit")), "off", block + " is virtual");
            end
            testCase.verifyEqual(sort(modelEquivalenceTest.functions(model)), sort([models.pagePath(modelEquivalenceTest.Functions'); ...
                "monitor/signals/" + ["flight_readout"; "chart_readout"]]));
        end

        function truthReachesOnlyTheEstimator(testCase)
            % ADR-0001 D10: what the flight stack gets from the vehicle, and who reads it.
            model = modelEquivalenceTest.Model;
            load_system(testCase.file());
            topics = ["vehicle_local_position", "vehicle_attitude", "vehicle_angular_velocity"] + "_groundtruth";
            in = find_system(model + "/flight_stack", "MatchFilter", @Simulink.match.allVariants, ...
                "SearchDepth", 1, "BlockType", "Inport");
            testCase.verifyEqual(unique(string(get_param(in, "PortName"))), "vehicle_state", "inputs of flight_stack");
            testCase.verifyEqual(sort(string(get_param(in, "Element"))), sort(topics'), "elements the flight stack reads");
            ports = get_param(models.pagePath(model + "/vehicle/g1/truth_publisher"), "PortHandles");
            for port = ports.Outport(1:3)
                readers = modelEquivalenceTest.readers(model, port);
                testCase.verifyNotEmpty(readers);
                testCase.verifyTrue(all(startsWith(readers, models.pagePath("flight_stack/g1/estimator/"))), strjoin(readers));
            end
            shown = find_system(model + "/vehicle", "SearchDepth", 1, "BlockType", "Outport", "PortName", "vehicle_data");
            testCase.verifyEqual(sort(string(get_param(shown, "Element"))), ["esc_status"; "power_bus"; "rotor_telemetry"; "state_of_charge"], ...
                "what the pages that observe get from the vehicle: no truth topic");
        end

        function everyCrossingLineIsNamed(testCase)
            % ADR-0006 D78 rule 1: the name is set at the port of the block that produces the signal. A line that starts at
            % a subsystem or an input port carries a signal named further up, so its producer is the one checked.
            model = modelEquivalenceTest.Model;
            load_system(testCase.file());
            blocks = string(find_system(model, "LookUnderMasks", "graphical", "MatchFilter", @Simulink.match.allVariants, ...
                "Type", "Block"));
            hidden = model + "/" + modelEquivalenceTest.functions(model) + "/";
            checked = 0;
            for block = blocks'
                type = string(get_param(block, "BlockType"));
                if any(startsWith(block, hidden)) || ismember(type, ["Inport", "From"]) ...   % a From tag carries a named signal too
                        || (type == "SubSystem" && string(get_param(block, "SFBlockType")) == "NONE" ...
                        && string(get_param(block, "Variant")) == "off")   % a Variant Subsystem names its outputs
                    continue
                end
                for port = reshape(get_param(block, "PortHandles").Outport, 1, [])
                    testCase.verifyNotEqual(string(get_param(get_param(port, "Line"), "Name")), "", block);
                    checked = checked + 1;
                end
            end
            testCase.verifyGreaterThan(checked, 60);
            % The virtual buses between the top-level blocks are formed at their outputs; the port gives them their name.
            out = string(find_system(model, "MatchFilter", @Simulink.match.allVariants, "SearchDepth", 2, "BlockType", "Outport"));
            testCase.verifyEqual(unique(string(get_param(out, "PortName"))), ["actuator_outputs"; "flight_stack_data"; "scenario"; ...
                "vehicle_data"; "vehicle_state"]);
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
            testCase.verifyTrue(hasVariable(workspace, "p") && hasVariable(workspace, "ic") && hasVariable(workspace, "k"));
            out = sim(Simulink.SimulationInput(model).setModelParameter("StopTime", "0.1"));
            testCase.verifyEmpty(out.ErrorMessage);
            testCase.verifyFalse(bdIsDirty(model), "sim leaves the model clean");
            path(saved);
            run_flight(runLoopGoldenTest.externalWrench());
            testCase.verifyFalse(bdIsDirty(model), "run_flight leaves the model clean");
        end
    end
end
