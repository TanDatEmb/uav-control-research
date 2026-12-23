function panel = dashboard_panel(name)
%DASHBOARD_PANEL Sliders on tunable values and lamps on flight states, below the top-level blocks (issue #98, ADR-0006 D79).
%   dashboard_panel(name) adds the panel to the open model name; tools/build_first_flight_model.m calls it last.
%   panel = dashboard_panel() returns the table without a model: panel.sliders (block, field of k, limits, a block that reads
%   the field) and panel.lamps (block, source block, output port). The block name is the name of the value or of the signal.
%   A slider is bound to one scalar of k in the model workspace, so it acts from the next sample of a running simulation, also
%   under Fast Restart. It changes k in the open model only: such a run is exploratory, tools/run_flight.m always takes k
%   from models.firstFlightSetup, and the model is never saved. ic does not follow a slider:
%   the initial state stays the one computed for the k of the setup.
%   Right after loading, Simulink R2025b passes on only the first move of each slider: update the diagram (Ctrl+D) or run once
%   before tuning, then every move acts (measured, #98). The note on the canvas says so.
%   The lamps observe scalar signals of G1 or slower (green for 1, grey for 0). The panel has no lines.
    rate = "flight_stack/g1/mc_rate_control";
    attitude = "flight_stack/g2/mc_att_control";
    sequencer = "flight_stack/g3/flight_sequencer";
    panel.sliders = [ ...
        "MC_ROLLRATE_P", "gains.MC_ROLLRATE_P", "0", "0.5", rate; ...
        "MC_PITCHRATE_P", "gains.MC_PITCHRATE_P", "0", "0.5", rate; ...
        "MC_YAWRATE_P", "gains.MC_YAWRATE_P", "0", "0.6", rate; ...
        "MC_ROLL_P", "gains.MC_ROLL_P", "0", "12", attitude; ...
        "MC_PITCH_P", "gains.MC_PITCH_P", "0", "12", attitude; ...
        "MC_YAW_P", "gains.MC_YAW_P", "0", "5", attitude; ...
        "north_offset_m", "flight_sequence.offset_m(1,2)", "0", "5", sequencer; ...
        "down_offset_m", "flight_sequence.offset_m(3,2)", "-5", "-1", sequencer; ...
        "force_forward_n", "external_wrench.force_frd_n(1)", "-5", "5", "scenario/g0/external_wrench_events"];
    panel.lamps = [ ...
        "in_contact", "vehicle/g1/truth_publisher", "4"; "rate_landed", "flight_stack/g1/mc_rate_control", "3"; ...
        "torque_setpoint_achieved", "flight_stack/g1/control_allocator", "2"; ...
        "sequence_taken_off", "flight_stack/g3/flight_sequencer", "3"; ...
        "sequence_disarmed", "flight_stack/g3/flight_sequencer", "4"];
    if nargin < 1, return, end

    blocks = string(find_system(name, "SearchDepth", 1, "MatchFilter", @Simulink.match.allVariants, "Type", "Block"));
    boxes = cell2mat(get_param(cellstr(blocks), "Position"));
    left = min(boxes(:, 1));
    top = max(boxes(:, 4)) + 100;
    note = Simulink.Annotation(name, "Dashboard: press Ctrl+D once after opening the model, then move the sliders.");
    note.Position = [left, top - 35];
    for i = 1:size(panel.sliders, 1)
        row = panel.sliders(i, :);
        corner = [left + 220 * mod(i - 1, 3), top + 110 * floor((i - 1) / 3)];
        add_block("simulink_hmi_blocks/Slider", name + "/" + row(1), "Position", [corner, corner + [180 60]], ...
            "ShowName", "on", "HideAutomaticName", "off", "LabelPosition", "Hide", ...   % its own label shows only "k"
            "Limits", [double(row(3)), -1, double(row(4))]);   % -1: automatic tick interval
        source = Simulink.HMI.ParamSourceInfo;
        source.BlockPath = Simulink.BlockPath(char(name + "/" + row(5)));   % a block that uses the variable
        source.VarName = 'k';
        source.WksType = 'model';
        source.Element = char(row(2));
        source.Label = char(row(2));   % hidden on the canvas; tools/model_dump.m shows it, Element reads back empty
        set_param(name + "/" + row(1), "Binding", source);
    end
    top = top + 110 * ceil(size(panel.sliders, 1) / 3);
    states = struct("Value", {0, 1}, "Color", {[0.6 0.6 0.6], [0.2 0.7 0.2]});
    for i = 1:size(panel.lamps, 1)
        row = panel.lamps(i, :);
        corner = [left + 170 * (i - 1), top];
        signal = Simulink.HMI.SignalSpecification;
        signal.BlockPath = Simulink.BlockPath(char(name + "/" + row(2)));
        signal.OutputPortIndex = double(row(3));
        add_block("simulink_hmi_blocks/Lamp", name + "/" + row(1), "Position", [corner, corner + [50 50]], ...
            "ShowName", "on", "HideAutomaticName", "off", "LabelPosition", "Hide", "StateColors", states, "Binding", signal);
    end
end
