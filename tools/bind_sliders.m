function bind_sliders(m)
%BIND_SLIDERS Connect each slider of the page monitor to its value of k, or to nothing when this flight has no such value (#330).
%   The two offset sliders move a waypoint of k.flight_sequence.offset_m. A start in the air (k.air) and a mission have none:
%   a slider left bound to it makes Simulink report "Unable to evaluate expression" at Run. Runs at every start of the
%   model and at a choice in Settings (tools/canvas_values.m), and after a run tool has put the k of the open model back
%   (tools/sim_flight.m), so the sliders are back with the next flight that has waypoints. A slider that is connected again passes
%   on only its first move until the next run or update (Ctrl+D), like every slider after loading (tools/monitor_panel.m).
%   The caller keeps the changed mark.
    m = string(m);
    k = get_param(m, "ModelWorkspace").getVariable("k").Value;
    for row = monitor_panel().sliders'
        b = m + "/monitor/" + row(1);
        if getSimulinkBlockHandle(b) < 0, continue, end   % a model of the build script has no page monitor
        bound = ~isempty(get_param(b, "Binding"));
        if bound == hasValue(k, row(2)), continue, end
        source = [];
        if ~bound
            source = Simulink.HMI.ParamSourceInfo;
            source.BlockPath = Simulink.BlockPath(char(m + "/" + row(5)));   % a block that uses the variable
            source.VarName = 'k'; source.WksType = 'model';
            source.Element = char(row(2)); source.Label = char(row(2));
        end
        set_param(b, "Binding", source);
    end
end

function yes = hasValue(k, element)
    % Is k.<element> there? element is a path of fields, the last one perhaps with an index: "gains.MC_ROLL_P", "a.b(3,2)".
    parts = split(element, "."); yes = true;
    for name = extractBefore(parts + "(", "(")'
        yes = isstruct(k) && isscalar(k) && isfield(k, name);
        if ~yes, return, end
        k = k.(name);
    end
end
