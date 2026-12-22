function lines = model_dump(model)
%MODEL_DUMP Canonical text dump of a flat Simulink model, for comparing two builds (issue #56).
%   lines = model_dump(model) returns a sorted string column: the model settings that matter for simulation, the
%   model workspace source, one line per top-level block (path, block type, key parameters including sample times,
%   initial conditions and Rate Transition settings; for a MATLAB Function block its script, sample time and data),
%   one line per logged port and one line per connection (source block/port -> destination block/port).
%   Positions, timestamps and other file metadata are left out, so two builds from the same script give the same
%   dump. model is a loaded model name.
    model = string(model);
    lines = strings(0, 1);
    for name = ["Solver", "SolverType", "FixedStep", "StopTime", "EnableMultiTasking", "AutoInsertRateTranBlk", ...
            "DefaultParameterBehavior", "DataDictionary", "EnableAccessToBaseWorkspace", "SignalLogging", ...
            "SignalLoggingName", "SaveOutput", "SaveTime", "SaveState", "SaveFormat", "AlgebraicLoopMsg", ...
            "SingleTaskRateTransMsg", "MultiTaskRateTransMsg", "UnconnectedInputMsg", "UnconnectedOutputMsg", ...
            "UnconnectedLineMsg", "UnitsInconsistencyMsg", "PreLoadFcn", "PostLoadFcn", "InitFcn", "StartFcn", ...
            "PauseFcn", "ContinueFcn", "StopFcn", "PreSaveFcn", "PostSaveFcn", "CloseFcn"]
        lines(end + 1) = "model " + name + " = " + string(get_param(model, name)); %#ok<AGROW>
    end
    workspace = get_param(model, "ModelWorkspace");
    lines(end + 1) = "workspace " + string(workspace.DataSource) + ": " + string(workspace.MATLABCode);
    keys = struct("UnitDelay", ["InitialCondition", "SampleTime"], ...
        "RateTransition", ["Integrity", "Deterministic", "X0", "OutPortSampleTime"], ...
        "Constant", ["Value", "OutDataTypeStr", "SampleTime"], "DigitalClock", "SampleTime", ...
        "Terminator", strings(1, 0), "SubSystem", strings(1, 0));
    blocks = string(find_system(model, "SearchDepth", 1, "Type", "Block"));
    for block = blocks'
        type = string(get_param(block, "BlockType"));
        rel = extractAfter(block, model + "/");
        if ~isfield(keys, type)
            error("model_dump:type", "no dump rule for block %s of type %s", rel, type);
        end
        text = "block " + rel + " : " + type;
        for key = keys.(type)
            text = text + " | " + key + " = " + string(get_param(block, key));
        end
        for callback = ["InitFcn", "StartFcn", "StopFcn", "OpenFcn", "LoadFcn", "CopyFcn", "DeleteFcn"]
            code = string(get_param(block, callback));
            if code ~= ""
                text = text + " | " + callback + " = " + code;
            end
        end
        lines(end + 1) = text; %#ok<AGROW>
        if type == "SubSystem"
            chart = sfroot().find("-isa", "Stateflow.EMChart", "Path", char(block));
            if isempty(chart)
                error("model_dump:subsystem", "%s is a subsystem but not a MATLAB Function block", rel);
            end
            lines(end + 1) = "function " + rel + " : update " + string(chart.ChartUpdate) + " | sample time " ...
                + string(chart.SampleTime) + " | script " + strjoin(splitlines(string(chart.Script)), " \n "); %#ok<AGROW>
            for d = reshape(chart.find("-isa", "Stateflow.Data"), 1, [])
                text = "data " + rel + "." + string(d.Name) + " : " + string(d.Scope) + " | " ...
                    + string(d.DataType) + " | size " + string(d.Props.Array.Size);
                if d.Scope == "Parameter"
                    text = text + " | tunable " + string(d.Tunable);
                end
                lines(end + 1) = text; %#ok<AGROW>
            end
        end
        ports = get_param(block, "PortHandles");
        for k = 1:numel(ports.Outport)
            port = ports.Outport(k);
            if get_param(port, "DataLogging") == "on"
                lines(end + 1) = "log " + rel + "/" + k + " as " + string(get_param(port, "DataLoggingName")); %#ok<AGROW>
            end
            line = get_param(port, "Line");
            if line == -1
                continue
            end
            for dst = reshape(get_param(line, "DstPortHandle"), 1, [])
                lines(end + 1) = "line " + rel + "/" + k + " -> " ...
                    + extractAfter(string(get_param(dst, "Parent")), model + "/") + "/" ...
                    + string(get_param(dst, "PortNumber")); %#ok<AGROW>
            end
        end
    end
    lines = sort(lines(:));
end
