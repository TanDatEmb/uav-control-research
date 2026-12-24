function lines = model_dump(model)
%MODEL_DUMP Canonical text dump of a Simulink model, for comparing two files or two builds (issues #56, #97, #241).
%   lines = model_dump(model) returns a sorted string column for the loaded model: its settings and configuration, the model
%   workspace source, one line per block at every level (path, type, parameters), one per MATLAB Function script and per
%   data item of it, one per port with settings of its own, one per connection (source block/port -> destination
%   block/port), one per line name and one per area or annotation that runs code.
%
%   Nothing is left out by omission. Every parameter that can be written is in the dump, for a block when it differs from
%   the default of its type; the exceptions are named one by one in the lists Look, Repeated and State below. Simulink's own
%   attributes "graphical" and "never-save" do not decide: the solver settings, the element of a bus port and the signal
%   behind a gauge carry them. A block type, a value or a library link without a rule is an error (model_dump:type, :value,
%   :link), never a silent gap.
%
%   So equal dumps mean that only these can differ: places, sizes, line routes, colours, fonts, the drawing of mask icons
%   and the texts of areas and annotations; the C code mappings, which only code generation reads; and the content of the
%   data dictionary, of which only the name is in the dump, so a change of that file needs a check of its own. An icon or a
%   text that can run code (any command but a drawing command, a link to a command, a callback) is in the dump, and so are
%   the look of gauges and the initialization of masks. Newlines are written as \n. The model is not changed.
    model = string(model);
    Types = ["UnitDelay", "RateTransition", "Constant", "DigitalClock", "Terminator", "SubSystem", "Inport", "Outport", ...
        "From", "Goto", "SliderBlock", "LampBlock", "CustomCallbackButton", "CustomWebBlock", "CustomTuningWebBlock", ...
        "DashboardScope"];
    % Parameters that ObjectParameters does not list, per type.
    Hidden = struct("CustomCallbackButton", ["ClickFcn", "PressFcn", "Configuration"], "CustomWebBlock", "Configuration", ...
        "CustomTuningWebBlock", "Configuration");
    % Defaults of the never-save parameters: asking a built-in block for one of them can crash MATLAB R2025b.
    Usual = struct("StorageClass", 'Auto', "BusVirtuality", 'inherit', "DataMode", 'inherit', ...
        "MessageQueueUseDefaultAttributes", 'on', "MessageQueueCapacity", '1', "MessageQueueType", 'LIFO', ...
        "MessageQueueOverwriting", 'on');
    blocks = string(find_system(model, "LookUnderMasks", "all", "MatchFilter", @Simulink.match.allVariants, ...
        "IncludeCommented", "on", "Type", "Block"));
    type = string(get_param(cellstr(blocks), "BlockType"));
    kind = strings(size(blocks));   % NONE, or the kind of Stateflow block
    kind(type == "SubSystem") = string(get_param(cellstr(blocks(type == "SubSystem")), "SFBlockType"));
    charts = blocks(kind == "MATLAB Function");
    inside = ismember(string(get_param(cellstr(blocks), "Parent")), charts);   % generated blocks: script and data stand for them
    blocks = blocks(~inside); type = type(~inside); kind = kind(~inside);
    rel = extractAfter(blocks, model + "/");

    unknown = find(~ismember(type, Types) | ~ismember(kind, ["", "NONE", "MATLAB Function"]), 1);
    if ~isempty(unknown)
        error("model_dump:type", "no dump rule for block %s of type %s %s", rel(unknown), type(unknown), kind(unknown));
    end
    linked = string(get_param(cellstr(blocks), "ReferenceBlock")) ~= "";
    linked(type == "SubSystem") = linked(type == "SubSystem") ...
        | string(get_param(cellstr(blocks(type == "SubSystem")), "ReferencedSubsystem")) ~= "";
    if any(linked)
        error("model_dump:link", "block %s is a link: its content is in another file", rel(find(linked, 1)));
    end

    text = "block " + rel + " : " + type;
    group = alike(blocks, type);
    for g = 1:max([0; group])
        at = find(group == g);
        [names, delegated] = parameters(blocks(at(1)));
        list = names;
        if isfield(Hidden, type(at(1))), list = union(list, Hidden.(type(at(1)))); end
        for name = list
            usual = [];   % no default known: every value that is not empty is written
            if isfield(Usual, name)
                usual = Usual.(name);
            elseif ~ismember(name, [delegated, "ClickFcn", "PressFcn", "Configuration"])
                try
                    usual = get_param("built-in/" + type(at(1)), name);
                catch   % a few are known to blocks in a model only, such as DeleteChildFcn
                end
            end
            values = get_param(cellstr(blocks(at)), name);
            for k = reshape(find(~cellfun(@(v) isequal(v, usual) || (isempty(v) && isempty(usual)), values)), 1, [])
                text(at(k)) = text(at(k)) + " | " + setting(name, values{k}, rel(at(k)));
            end
        end
    end
    masked = string(get_param(cellstr(blocks), "Mask")) == "on";
    for k = find(masked)', plainMask(blocks(k), rel(k)); end
    icons = string(get_param(cellstr(blocks), "MaskDisplay"));
    masked = masked & ~arrayfun(@onlyDraws, icons);
    icons = "mask " + rel(masked) + " : " + icons(masked);
    lines = [modelLines(model); workspaceLine(model); text; icons; portLines(model, blocks, rel); annotationLines(model)];
    for k = find(kind == "MATLAB Function")'
        lines = [lines; chartLines(blocks(k), rel(k))]; %#ok<AGROW>
    end
    lines = sort(replace(replace(lines, "\", "\\"), newline, "\n"));
end

function lines = modelLines(model)
    % Settings of the model and of its active configuration set.
    State = ["Name", "Created", "Creator", "ModifiedComment", "ModifiedHistory", "ModifiedByFormat", ...
        "ModifiedDateFormat", "ModelVersionFormat", "LastModifiedBy", "LastModifiedDate", "RTWModifiedTimeStamp", "Dirty", ...
        "Lock", "HiliteAncestors", "CurrentBlock", "Location", "Open", "ScrollbarOffset", "ZoomFactor", ...
        "ModelBrowserVisibility", "ShowGrid", "GridSpacing", "SDINewDataAvailable", "ParameterValuesStruct"];
    % Stored settings that ObjectParameters does not list.
    Hidden = ["AlgebraicLoopSolver", "BlockIODiagnostic", "ExportedTasksRateTransMsg", "InsertRTBMode", ...
        "LossOfSymbolicDimsSimulationWarning", "RowMajorDimensionSupport", "SignalLoggingSaveFormat", "StreamToWorkspace", ...
        "SymbolicDimMinMaxWarning", "VisualizeSimOutput"];
    configuration = getActiveConfigSet(model);
    if ~isa(configuration, "Simulink.ConfigSet")
        error("model_dump:link", "the configuration set of %s is a reference: its content is elsewhere", model);
    end
    % A setting that only a component of the configuration set lists is written too, so the list above need not be complete.
    names = union(setdiff(parameters(model), State), Hidden);
    known = [names, "Components"];
    lines = strings(0, 1);
    parts = reshape(configuration.Components, 1, []);
    while ~isempty(parts)
        part = parts(1);
        parts = [parts(2:end), reshape(part.Components, 1, [])];
        for name = setdiff(string(part.getProp)', known)
            try
                value = get_param(part, name);
            catch ME
                value = unread(ME);
            end
            lines(end + 1, 1) = "model " + class(part) + " " + setting(name, value, "model " + name); %#ok<AGROW>
        end
    end
    for name = names
        try
            value = get_param(model, name);
        catch ME
            value = unread(ME);
        end
        lines(end + 1, 1) = "model " + setting(name, value, "model " + name); %#ok<AGROW>
    end
end

function line = workspaceLine(model)
    workspace = get_param(model, "ModelWorkspace");
    if string(workspace.DataSource) == "MATLAB Code"
        line = "workspace MATLAB Code: " + string(workspace.MATLABCode);
    elseif string(workspace.DataSource) == "Model File" && isempty(workspace.whos)
        line = "workspace Model File: empty";
    else
        error("model_dump:value", "no dump rule for variables of a model workspace from %s", workspace.DataSource);
    end
end

function group = alike(objects, type)
    % Number of the group of each object: same type, same parameters with the same attributes.
    group = zeros(size(objects));
    known = cell(0, 2);
    for k = 1:numel(objects)
        list = get_param(objects(k), "ObjectParameters");
        g = find(cellfun(@(t) t == type(k), known(:, 1)) & cellfun(@(l) isequal(l, list), known(:, 2)), 1);
        if isempty(g)
            known(end + 1, :) = {type(k), list}; %#ok<AGROW>
            g = size(known, 1);
        end
        group(k) = g;
    end
end

function [names, delegated] = parameters(object)
    % The parameters of a model, block or port that can be written and are neither its look nor a repetition;
    % delegated: those that Simulink marks as never-save because it stores them in another form.
    Look = ["Name", "HiliteAncestors", "Selected", "Position", "Rotation", "Orientation", "BlockRotation", "BlockMirror", "ForegroundColor", "BackgroundColor", ...
        "ScreenColor", "DropShadow", "NamePlacement", "NameLocation", "ShowName", "HideAutomaticName", ...
        "AttributesFormatString", "FontName", "FontSize", "FontWeight", "FontAngle", "LabelPosition", "IconDisplay", ...
        "ShowPortLabels", "Location", "Open", "ScrollbarOffset", "ZoomFactor", "ModelBrowserVisibility", "CurrentBlock", ...
        "PortBlocksUseCompactNotation", "MaskToolTipString", "MaskBlockDVGIcon", "MaskIconFrame", "MaskIconOpaque", ...
        "MaskIconRotate", "MaskPortRotate", "MaskIconUnits"];
    Repeated = ["MaskDisplay", "MaskObject", "MaskEnables", "MaskPrompts", "MaskStyles", ...
        "MaskTunableValues", "MaskToolTipsDisplay", "MaskVisibilities", "MaskVarAliases", "MaskTabNames", ...
        "ParameterValuesStruct", "SourceLibraryInfo", "ReferenceBlock", "LinkStatus", "BlockKeywords", "PropagatedSignals", ...
        "SignalNameFromLabel"];
    list = get_param(object, "ObjectParameters");
    names = string(fieldnames(list))';
    fixed = arrayfun(@(name) any(ismember(["read-only", "write-only"], string(list.(name).Attributes))), names);
    names = setdiff(names(~fixed), [Look, Repeated], "stable");
    delegated = names(arrayfun(@(name) ismember("never-save", string(list.(name).Attributes)), names));
end

function plainMask(block, rel)
    % Initialization code is in the dump; parameters and controls with a callback have no rule.
    mask = get_param(block, "MaskObject");
    if ~isempty(mask.Parameters) || calls(mask.getDialogControls())
        error("model_dump:value", "no dump rule for the parameters or controls of the mask of %s", rel);
    end
end

function yes = onlyDraws(icon)
    % True when the drawing of a mask is a list of drawing commands with literal arguments, each closed on its line, and
    % comments: such an icon cannot run other code. Anything else, such as a transpose, does not match and is written.
    Text = "[ \t]*'(?:[^'\r\n]|'')*'[ \t]*";
    Number = "(?:[-+*/\d:; \t\[\]]|\.(?!\.))+";
    Argument = "(?:" + Text + "|" + Number + ")";
    Command = "(?:image|text|disp|color|port_label|plot|patch)\(" + Argument + "(?:," + Argument + ")*\)";
    rest = regexprep(icon, "^(?:[ \t\r\n;,]|%[^\r\n]*(?=[\r\n]|$)|" + Command + ")*$", "", "once");
    yes = strlength(rest) == 0 && ~contains(icon, "Fcn");
end

function found = calls(controls)
    found = false;
    for control = reshape(controls, 1, [])
        found = found || (isprop(control, "Callback") && ~isempty(control.Callback)) ...
            || (isprop(control, "DialogControls") && calls(control.DialogControls));
    end
end

function value = unread(ME)
    % A setting that Simulink ignores because of another one, which is in the dump; any other error stops the dump.
    if ~ismember(ME.identifier, "Simulink:ConfigSet:IgnoredParam"), rethrow(ME); end
    value = {'ignored by Simulink'};
end

function text = setting(name, value, where)
    % "name = text" for a text, "name := value" for any other class; a bar in the value is doubled.
    sign = " := ";
    if ischar(value) || (isstring(value) && isscalar(value)), sign = " = "; end
    text = name + sign + replace(written(value, where), "|", "||");
end

function text = written(value, where)
    % One text per value, different for different values. A path in a binding leaves out the model.
    if ischar(value) && size(value, 1) <= 1
        text = string(value);
        if isempty(value), text = ""; end
    elseif isnumeric(value) || islogical(value)
        text = string(mat2str(reshape(value, size(value, 1), []), 17, "class"));
        if isa(value, "double"), text = string(mat2str(reshape(value, size(value, 1), []), 17)); end
        if ~ismatrix(value), text = "size " + mat2str(size(value)) + " " + text; end
    elseif isstring(value) || ischar(value) || iscell(value)
        parts = strings(1, numel(value));
        if ischar(value), value = cellstr(value); parts = strings(1, numel(value)); end
        for k = 1:numel(value)
            item = value(k);
            if iscell(item), item = item{1}; end
            if isstring(item) && isscalar(item), item = char(item); end   % a missing string is an error here
            parts(k) = written(item, where);
            if ischar(item) && size(item, 1) <= 1, parts(k) = quoted(parts(k)); end
        end
        text = "{" + strjoin(["", parts], " ") + "}";
        if isstring(value), text = "string " + text; end
        if isscalar(value) && isstring(value), text = string(value); end
        if ~isrow(value), text = "size " + mat2str(size(value)) + " " + text; end
    elseif isstruct(value) || ismember(class(value), ["Simulink.HMI.SignalSpecification", "Simulink.HMI.ParamSourceInfo", ...
            "coder.coverage.CodeCoverageSettings"])
        text = "";
        for k = 1:numel(value)
            if isstruct(value), names = sort(string(fieldnames(value)))'; else, names = string(properties(value))'; end
            fields = strings(size(names));
            for i = 1:numel(names)
                item = value(k).(names(i));
                if isstring(item) && isscalar(item), item = char(item); end
                content = written(item, where);
                if ischar(item) && size(item, 1) <= 1, content = quoted(content); end
                fields(i) = names(i) + " " + content;
            end
            text = text + "(" + strjoin(fields, ", ") + ")";
        end
        if ~isscalar(value)
            text = "size " + mat2str(size(value)) + " " + text;
            if isstruct(value), text = text + " fields " + strjoin(["", sort(string(fieldnames(value)))'], " "); end
        end
    elseif isa(value, "Simulink.BlockPath")
        path = string(value.convertToCell());
        inside = contains(path, "/");
        path(inside) = extractAfter(path(inside), "/");
        text = strjoin(["", reshape(path, 1, [])], " > ");
        if ~isempty(value.SubPath), text = text + " : " + value.SubPath; end
    elseif isa(value, "Simulink.SimulationData.ModelLoggingInfo") && value.LoggingMode == "LogAllAsSpecifiedInModel"
        text = "LogAllAsSpecifiedInModel";
    elseif isa(value, "simulink.schedule.OrderedSchedule") && isempty(value.Events)
        order = value.Order;
        text = strjoin(["", (string(order.Properties.RowNames) + " " + order.Index + " " + string(order.Type) + " " ...
            + string(order.Trigger))'], ", ");
    elseif isa(value, "slprops.hdlmdlprops")
        text = written(value.mdlProps, where);
    else
        error("model_dump:value", "no dump rule for a value of class %s in %s", class(value), where);
    end
end

function text = quoted(text)
    text = """" + replace(text, """", """""") + """";
end

function lines = chartLines(block, rel)
    % Script, options and data of a MATLAB Function block.
    chart = sfroot().find("-isa", "Stateflow.EMChart", "Path", char(block));
    parts = classes(chart.find());
    other = setdiff(parts, ["Stateflow.EMChart", "Stateflow.Data"]);
    if ~isempty(other)   % a trigger, a function call, a message
        error("model_dump:type", "no dump rule for a %s of the MATLAB Function block %s", other(1), rel);
    end
    lines = "function " + rel + " : " + settings(chart, "Name") + "Script = " + string(chart.Script);
    for d = reshape(chart.find("-isa", "Stateflow.Data"), 1, [])
        lines(end + 1, 1) = "data " + rel + "." + string(d.Name) + " : " + settings(d, "Name"); %#ok<AGROW>
    end
end

function names = classes(objects)
    names = strings(1, numel(objects));
    for k = 1:numel(objects), names(k) = class(objects(k)); end
end

function text = settings(object, known)
    % All settings of a Stateflow object but the known ones, those of the objects that belong to it included.
    Skip = ["Path", "Script", "Machine", "Inputs", "Outputs", "Id", "SSIdNumber", "CompiledSize", "CompiledType", ...
        "OutputState", "Debug", "Dirty", "Iced", "Locked", "hadBreakpoints", "PaperOrientation", "PaperPositionMode", ...
        "PaperPosition", "PaperSize", "PaperUnits", "PaperType", "TiledPaperMargins", "TiledPageScale", "ShowPageBoundaries"];
    Parts = "Stateflow." + ["DataProps", "DataRange", "DataArray", "DataType", "FixptType", "Unit", "SigLoggingInfo"];
    values = get(object);
    text = "";
    for name = setdiff(string(fieldnames(values))', [Skip, known])
        value = values.(name);
        if ismember(class(value), Parts), value = "(" + settings(value, strings(1, 0)) + ")"; end
        text = text + setting(name, value, name) + " | ";
    end
end

function lines = portLines(model, blocks, rel)
    % Settings of the ports that differ from a new port, the names of the lines and the connections.
    Usual = struct("TestPoint", "off", "MustResolveToSignalObject", "off", "StorageClass", "Auto", "DataLogging", "off", ...
        "DataLoggingNameMode", "SignalName", "DataLoggingDecimateData", "off", "DataLoggingDecimation", "2", ...
        "DataLoggingSampleTime", "-1", "DataLoggingLimitDataPoints", "off", "DataLoggingMaxPoints", "5000", ...
        "ShowPropagatedSignals", "off", "ShowSigGenPortName", "on");
    ports = zeros(0, 1); names = strings(0, 1); family = strings(0, 1);
    for i = 1:numel(blocks)
        handles = get_param(blocks(i), "PortHandles");
        for f = string(fieldnames(handles))'
            n = numel(handles.(f));
            ports = [ports; reshape(handles.(f), [], 1)]; %#ok<AGROW>
            names = [names; rel(i) + "/" + (1:n)']; %#ok<AGROW>
            family = [family; repmat(f, n, 1)]; %#ok<AGROW>
        end
    end
    unknown = setdiff(family, ["Inport", "Outport", "Enable", "Trigger", "Ifaction", "Reset"]);
    if ~isempty(unknown), error("model_dump:type", "no dump rule for the connections of a port of kind %s", unknown(1)); end
    other = family ~= "Outport";
    names(other) = names(other) + " (" + family(other) + ")";
    text = strings(size(ports));
    group = alike(ports, family);
    for g = 1:max([0; group])
        at = find(group == g);
        f = family(at(1));
        for name = parameters(ports(at(1)))
            usual = "";
            if isfield(Usual, name), usual = Usual.(name); end
            if name == "PerturbationForJacobian" && f == "Inport", usual = "auto"; end
            for k = at'
                value = get_param(ports(k), name);
                if isempty(value), value = ''; end
                if written(value, names(k)) ~= usual, text(k) = text(k) + " | " + setting(name, value, names(k)); end
            end
        end
    end
    lines = "port " + names(text ~= "") + text(text ~= "");
    for k = find(~other)'
        if string(get_param(ports(k), "Name")) ~= ""
            lines(end + 1, 1) = "name " + names(k) + " = " + string(get_param(ports(k), "Name")); %#ok<AGROW>
        end
        line = get_param(ports(k), "Line");
        if line == -1, continue, end
        for dst = reshape(get_param(line, "DstPortHandle"), 1, [])
            to = target(model, dst);
            lines(end + 1, 1) = "line " + names(k) + " -> " + to; %#ok<AGROW>
        end
    end
    for line = reshape(find_system(model, "FindAll", "on", "LookUnderMasks", "all", "MatchFilter", @Simulink.match.allVariants, ...
            "IncludeCommented", "on", "Type", "line", "SrcPortHandle", -1, "LineParent", -1), 1, [])
        for dst = reshape(get_param(line, "DstPortHandle"), 1, [])
            lines(end + 1, 1) = "line nothing in " + extractAfter(string(get_param(line, "Parent")) + "/", "/") + " -> " ...
                + target(model, dst); %#ok<AGROW>
        end
    end
end

function to = target(model, port)
    % Block and number of an input port, or nothing.
    if port == -1, to = "nothing"; return, end
    to = extractAfter(string(get_param(port, "Parent")), model + "/") + "/" + string(get_param(port, "PortNumber"));
    if get_param(port, "PortType") ~= "inport", to = to + " (" + get_param(port, "PortType") + ")"; end
end

function lines = annotationLines(model)
    % The areas and annotations that run code: a callback, or a text with a link to a command. Other texts are layout.
    lines = strings(0, 1);
    for h = reshape(find_system(model, "FindAll", "on", "LookUnderMasks", "all", "MatchFilter", @Simulink.match.allVariants, ...
            "IncludeCommented", "on", "Type", "annotation"), 1, [])
        parent = extractAfter(string(get_param(h, "Parent")) + "/", "/");
        text = "";
        for name = ["ClickFcn", "LoadFcn", "DeleteFcn"]
            code = get_param(h, name);
            if ~isempty(code), text = text + " | " + setting(name, code, parent); end
        end
        if get_param(h, "UseDisplayTextAsClickCallback") == "on"
            text = text + " | " + setting("runs its text", get_param(h, "Name"), parent);
        end
        code = string(get_param(h, "Name"));
        Tag = "<a\>(?:[^>""']|""[^""]*""|'[^']*')*>";
        links = string(regexp(code, Tag, "match", "ignorecase"));
        if contains(regexprep(code, Tag, "", "ignorecase"), ["matlab", "href", "<a"], "IgnoreCase", true), links = code; end
        for link = links, text = text + " | " + setting("link", link, parent); end
        if text ~= "", lines(end + 1, 1) = "annotation " + parent + text; end %#ok<AGROW>
    end
end
