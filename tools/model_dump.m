function lines = model_dump(model)
%MODEL_DUMP Canonical text dump of a Simulink model, for comparing two builds (issues #56, #97).
%   lines = model_dump(model) returns a sorted string column: the model settings that matter for simulation, the
%   model workspace source, one line per block at every level (path, block type, key parameters including sample times,
%   initial conditions and Rate Transition settings; for a MATLAB Function block its script, sample time and data),
%   one line per logged port, one per connection (source block/port -> destination block/port) and one per line name.
%   Positions, timestamps and other file metadata are left out, so two builds from the same script give the same
%   dump. model is a loaded model name.
    model = string(model);
    lines = strings(0, 1);
    for name = ["Solver", "SolverType", "FixedStep", "StopTime", "EnableMultiTasking", "AutoInsertRateTranBlk", ...
            "DefaultParameterBehavior", "DataDictionary", "EnableAccessToBaseWorkspace", "SignalLogging", ...
            "SignalLoggingName", "SaveOutput", "SaveTime", "SaveState", "SaveFormat", "AlgebraicLoopMsg", ...
            "SingleTaskRateTransMsg", "MultiTaskRateTransMsg", "UnconnectedInputMsg", "UnconnectedOutputMsg", ...
            "UnconnectedLineMsg", "UnitsInconsistencyMsg", "PreLoadFcn", "PostLoadFcn", "InitFcn", "StartFcn", ...
            "SampleTimeColors", ...
            "SampleTimeAnnotations", "ShowPortDataTypes", "PortDataTypeDisplayFormat", "ShowPortUnits", ...
            "ShowLineDimensions", "ShowStorageClass", "ShowDesignRanges", "ShowAllPropagatedSignalLabels", ...
            "PauseFcn", "ContinueFcn", "StopFcn", "PreSaveFcn", "PostSaveFcn", "CloseFcn"]
        lines(end + 1) = "model " + name + " = " + string(get_param(model, name)); %#ok<AGROW>
    end
    workspace = get_param(model, "ModelWorkspace");
    lines(end + 1) = "workspace " + string(workspace.DataSource) + ": " + string(workspace.MATLABCode);
    keys = struct("UnitDelay", ["InitialCondition", "SampleTime"], ...
        "RateTransition", ["Integrity", "Deterministic", "X0", "OutPortSampleTime"], ...
        "Constant", ["Value", "OutDataTypeStr", "SampleTime"], "DigitalClock", "SampleTime", ...
        "Terminator", strings(1, 0), "SubSystem", "TreatAsAtomicUnit", "Inport", ["Port", "IsBusElementPort"], ...
        "Outport", ["Port", "IsBusElementPort"], "SliderBlock", strings(1, 0), "LampBlock", strings(1, 0));
    blocks = string(find_system(model, "LookUnderMasks", "none", "MatchFilter", @Simulink.match.allVariants, ...
        "Type", "Block"));
    charts = blocks(arrayfun(@(b) string(get_param(b, "BlockType")) == "SubSystem" ...
        && string(get_param(b, "SFBlockType")) == "MATLAB Function", blocks));
    inside = arrayfun(@(b) any(startsWith(b, charts + "/")), blocks);   % the hidden blocks of a MATLAB Function block
    blocks = blocks(~inside);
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
        if type == "SliderBlock" || type == "LampBlock"
            text = text + dashboard(block, type);
        end
        if (type == "Inport" || type == "Outport") && string(get_param(block, "IsBusElementPort")) == "on"
            text = text + " | PortName = " + string(get_param(block, "PortName")) + " | Element = " ...
                + string(get_param(block, "Element"));
        end
        if type == "SubSystem" && string(get_param(block, "Variant")) == "on"
            for key = ["VariantControlMode", "VariantActivationTime", "AllowZeroVariantControls"]
                text = text + " | " + key + " = " + string(get_param(block, key));
            end
        elseif type == "SubSystem" && string(get_param(block, "VariantControl")) ~= ""
            text = text + " | VariantControl = " + string(get_param(block, "VariantControl"));
        end
        for callback = ["InitFcn", "StartFcn", "StopFcn", "OpenFcn", "LoadFcn", "CopyFcn", "DeleteFcn"]
            code = string(get_param(block, callback));
            if code ~= ""
                text = text + " | " + callback + " = " + code;
            end
        end
        lines(end + 1) = text; %#ok<AGROW>
        if string(get_param(block, "Mask")) == "on"
            lines(end + 1) = "mask " + rel + " : " + string(get_param(block, "MaskDisplay")); %#ok<AGROW>
        end
        if ismember(block, charts)
            chart = sfroot().find("-isa", "Stateflow.EMChart", "Path", char(block));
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
            for flag = ["ShowPropagatedSignals", "MustResolveToSignalObject"]
                if get_param(port, flag) == "on"
                    lines(end + 1) = "port " + rel + "/" + k + " " + flag; %#ok<AGROW>
                end
            end
            line = get_param(port, "Line");
            if line == -1
                continue
            end
            if string(get_param(line, "Name")) ~= ""
                lines(end + 1) = "name " + rel + "/" + k + " = " + string(get_param(line, "Name")); %#ok<AGROW>
            end
            for dst = reshape(get_param(line, "DstPortHandle"), 1, [])
                lines(end + 1) = "line " + rel + "/" + k + " -> " ...
                    + extractAfter(string(get_param(dst, "Parent")), model + "/") + "/" ...
                    + string(get_param(dst, "PortNumber")); %#ok<AGROW>
            end
        end
    end
    for area = reshape(find_system(model, "MatchFilter", @Simulink.match.allVariants, "FindAll", "on", ...
            "Type", "annotation", "AnnotationType", "area_annotation"), 1, [])
        lines(end + 1) = "area " + extractAfter(string(get_param(area, "Parent")), model + "/") + " : " + string(get_param(area, "Name")); %#ok<AGROW>
    end
    lines = sort(lines(:));
end

function text = dashboard(block, type)
    % Binding and range or colours of a Dashboard block.
    binding = get_param(block, "Binding");
    path = extractAfter(string(binding.BlockPath.getBlock(1)), "/");
    if type == "SliderBlock"
        text = " | " + binding.WksType + " " + binding.VarName + " " + binding.Label + " via " + path + " | Limits = " ...
            + mat2str(get_param(block, "Limits"));
    else
        text = " | " + path + "/" + binding.OutputPortIndex + " | StateColors = " ...
            + jsonencode(get_param(block, "StateColors"));
    end
end
