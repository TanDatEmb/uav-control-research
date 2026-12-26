function pages = layout_extract(model)
%LAYOUT_EXTRACT Read the layout of every page of a model into the data layout_lint checks (issue #242).
%   pages = layout_extract("uav_first_flight") returns a struct array, one element per page (the model, every
%   subsystem and every variant choice; the inside of a MATLAB Function block is not a page); see layout_item for
%   the fields. The model is only read: it is loaded when it is not (and closed again), and nothing is set.
%   model is a model name or the path of a .slx file. A model that is loaded is read as it is in memory. Simulink holds one
%   model per name, so a path is refused while another file of that name is loaded.
%   Error ids: layout_extract:otherFile, layout_extract:noLines.
    model = string(model);
    [folder, name, ext] = fileparts(model);
    name = string(name);
    wasLoaded = bdIsLoaded(char(name));
    if ~wasLoaded
        if ext == "" && folder == ""
            load_system(char(name));
        else
            load_system(char(model));
        end
        closer = onCleanup(@() close_system(char(name), 0));
    elseif ext ~= "" || folder ~= ""
        loaded = string(get_param(char(name), "FileName"));
        if ~isSameFile(model, loaded)
            error("layout_extract:otherFile", "%s cannot be read while %s is loaded: close that model first.", model, loaded);
        end
    end
    paths = string(find_system(char(name), "LookUnderMasks", "all", "FollowLinks", "off", ...
        "MatchFilter", @Simulink.match.allVariants, "BlockType", "SubSystem"));
    keep = true(size(paths));
    for k = 1:numel(paths)
        keep(k) = ~isFunctionBlock(paths(k));
    end
    paths = sort(paths(keep));
    paths = unique([name; paths(:)], "stable");
    pages = repmat(layout_item("page", "", repmat(layout_item("block", "x", "Inport", [0 0 0 0]), 1, 0), ...
        repmat(layout_item("line", zeros(0, 2), "", 1, "", 1), 1, 0), repmat(layout_item("area", "", [0 0 0 0]), 1, 0)), ...
        1, 0);
    for path = paths'
        pages(end + 1) = readPage(path, name); %#ok<AGROW>
    end
end

function tf = isSameFile(given, loaded)
    [folder, ~, ext] = fileparts(given);
    if ext == "", given = given + ".slx"; end
    if folder == "" && isfile(given), given = fullfile(pwd, given);   % the current folder comes first
    elseif folder == "", given = string(which(char(given))); end
    tf = false;
    if given == "" || loaded == "", return, end   % not on the path, or never saved
    [found, a] = fileattrib(char(given));
    [saved, b] = fileattrib(char(loaded));
    tf = found && saved && strcmp(char(java.io.File(a.Name).getCanonicalPath()), char(java.io.File(b.Name).getCanonicalPath()));   % a link is the same file
end

function tf = isFunctionBlock(path)
    tf = false;
    try
        tf = string(get_param(char(path), "SFBlockType")) == "MATLAB Function";
    catch
    end
end

function page = readPage(path, model)
    blocks = string(find_system(char(path), "SearchDepth", 1, "LookUnderMasks", "all", "FollowLinks", "off", ...
        "MatchFilter", @Simulink.match.allVariants, "Type", "Block"));
    blocks = blocks(blocks ~= path);
    items = repmat(layout_item("block", "x", "Inport", [0 0 0 0]), 1, 0);
    for b = blocks'
        items(end + 1) = readBlock(b); %#ok<AGROW>
    end
    handles = find_system(char(path), "SearchDepth", 1, "LookUnderMasks", "all", "FollowLinks", "off", "MatchFilter", @Simulink.match.allVariants, ...
        "FindAll", "on", "Type", "line");
    lines = repmat(layout_item("line", zeros(0, 2), "", 1, "", 1), 1, 0);
    for h = reshape(handles, 1, [])
        if get_param(h, "LineParent") ~= -1, continue; end   % a branch is read through its parent
        lines = [lines, readLine(h, zeros(0, 2))]; %#ok<AGROW>
    end
    cls = "flow";
    if path ~= model && string(get_param(char(path), "Variant")) == "on"
        cls = "variant";
    elseif endsWith(path, ["/monitor", "/flight_analysis"])
        cls = "dashboard";
    end
    % guard: a page that holds lines must not come back without any, and a flow page of several subsystems must hold lines
    roots = nnz(arrayfun(@(h) get_param(h, "LineParent") == -1, reshape(handles, 1, [])));
    connected = false;
    for q = 1:numel(items)
        if any(items(q).type == ["SubSystem", "Goto", "From", "Outport", "Inport"]) && ~connected
            lh = get_param(char(blocks(q)), "LineHandles");
            connected = any([lh.Inport(:); lh.Outport(:)] > 0);
        end
    end
    if (connected && isempty(lines)) || (roots > 0 && isempty(lines)) || (nnz(string([items.type]) == "SubSystem") >= 2 && roots == 0 && cls == "flow")
        error("layout_extract:noLines", "%s: %d line handles but %d lines read; a lint on no lines proves nothing", path, roots, numel(lines));
    end
    notes = reshape(find_system(char(path), "SearchDepth", 1, "LookUnderMasks", "all", "FollowLinks", "off", "MatchFilter", @Simulink.match.allVariants, ...
        "FindAll", "on", "Type", "annotation", "AnnotationType", "area_annotation"), 1, []);
    areas = repmat(layout_item("area", "", [0 0 0 0]), 1, 0);
    for h = notes
        areas(end + 1) = layout_item("area", string(get_param(h, "Name")), get_param(h, "Position"), ...
            "fill", colorOf(get_param(h, "BackgroundColor"))); %#ok<AGROW>
    end
    page = layout_item("page", path, items, lines, areas, cls);
end

function item = readBlock(path)
    h = char(path);
    type = string(get_param(h, "BlockType"));
    ports = get_param(h, "PortHandles");
    ins = zeros(numel(ports.Inport), 2);
    for k = 1:numel(ports.Inport), ins(k, :) = get_param(ports.Inport(k), "Position"); end
    outs = zeros(numel(ports.Outport), 2);
    for k = 1:numel(ports.Outport), outs(k, :) = get_param(ports.Outport(k), "Position"); end
    portName = ""; tag = ""; tagVis = ""; value = ""; code = ""; icon = ""; iconBox = zeros(0, 4); footer = "";
    inLabels = strings(0, 1); outLabels = strings(0, 1);
    if any(type == ["Goto", "From"])
        tag = string(get_param(h, "GotoTag"));
    end
    if type == "Goto"
        tagVis = string(get_param(h, "TagVisibility"));
    end
    if any(type == ["Inport", "Outport"]) && string(get_param(h, "IsBusElementPort")) == "on"
        portName = string(get_param(h, "PortName"));
        element = string(get_param(h, "Element"));   % the signal of a bus element port is its Element; PortName is the port's own name
        if element ~= "", portName = element; end
    end
    if type == "Constant"
        value = string(get_param(h, "Value"));
    end
    if type == "SubSystem"
        [inLabels, outLabels] = portNames(h);
        code = scripts(h);
        if string(get_param(h, "Mask")) == "on"
            display = string(get_param(h, "MaskDisplay"));
            tok = regexp(display, "image\(\s*'([^']+)'\s*,\s*\[([^\]]+)\]", "tokens", "once");
            if ~isempty(tok)
                icon = string(tok{1});
                iconBox = sscanf(strrep(char(tok{2}), ",", " "), "%f")';
                if numel(iconBox) ~= 4, iconBox = zeros(0, 4); end   % not four numbers: the icon test reports it as missing
            end
            txt = regexp(display, "text\([^,]+,[^,]+,\s*'([^']*)'", "tokens");
            if ~isempty(txt), footer = string(txt{end}{1}); end
        end
    end
    item = layout_item("block", string(get_param(h, "Name")), type, get_param(h, "Position"), ins=ins, outs=outs, ...
        fill=colorOf(get_param(h, "BackgroundColor")), border=colorOf(get_param(h, "ForegroundColor")), ...
        showName=string(get_param(h, "ShowName")) == "on", nameBelow=string(get_param(h, "NamePlacement")) == "normal", tag=tag, tagVis=tagVis, icon=icon, iconBox=iconBox, ...
        footer=footer, inLabels=inLabels, outLabels=outLabels, code=code, value=value, portName=portName);
end

function [ins, outs] = portNames(h)
    ins = strings(0, 1); outs = strings(0, 1);
    kinds = ["Inport", "Outport"];
    for kind = kinds
        inner = string(find_system(h, "SearchDepth", 1, "LookUnderMasks", "all", "FollowLinks", "off", ...
            "MatchFilter", @Simulink.match.allVariants, "BlockType", kind));
        inner = inner(inner ~= string(h));
        names = strings(numel(inner), 1); num = zeros(numel(inner), 1);
        for k = 1:numel(inner)
            names(k) = string(get_param(char(inner(k)), "Name"));
            if strcmp(get_param(char(inner(k)), "IsBusElementPort"), "on")   % the block shows its PortName
                names(k) = string(get_param(char(inner(k)), "PortName"));
            end
            num(k) = str2double(get_param(char(inner(k)), "Port"));
        end
        [num, order] = unique(num);   % bus element blocks of one port share its number: one label per port
        if kind == "Inport", ins = names(order); else, outs = names(order); end
    end
end

function code = scripts(h)
%SCRIPTS The text of the MATLAB Function blocks directly inside a subsystem, or of the block itself.
    code = "";
    try
        if string(get_param(h, "SFBlockType")) == "MATLAB Function"
            chart = sfroot().find("-isa", "Stateflow.EMChart", "Path", h);
            code = string(chart.Script);
            return
        end
        inner = find_system(h, "SearchDepth", 1, "LookUnderMasks", "all", "FollowLinks", "off", ...
            "MatchFilter", @Simulink.match.allVariants, "SFBlockType", "MATLAB Function");
        for k = 1:numel(inner)
            chart = sfroot().find("-isa", "Stateflow.EMChart", "Path", inner{k});
            code = code + newline + string(chart.Script);
        end
    catch
        code = "";
    end
end

function lines = readLine(h, prefix)
    pts = get_param(h, "Points");
    pts = [prefix; pts];
    pts = pts([true; any(diff(pts, 1, 1) ~= 0, 2)], :);   % branch points appear twice
    kids = reshape(get_param(h, "LineChildren"), 1, []);
    lines = repmat(layout_item("line", zeros(0, 2), "", 1, "", 1), 1, 0);
    if ~isempty(kids)
        for k = kids
            lines = [lines, readLine(k, pts)]; %#ok<AGROW>
        end
        return
    end
    src = ""; sp = 1; dst = ""; dp = 1;
    srcPort = get_param(h, "SrcPortHandle");
    dstPort = get_param(h, "DstPortHandle");
    if srcPort > 0
        src = string(get_param(get_param(h, "SrcBlockHandle"), "Name"));
        sp = get_param(srcPort, "PortNumber");
    end
    if numel(dstPort) == 1 && dstPort > 0
        dst = string(get_param(get_param(h, "DstBlockHandle"), "Name"));
        dp = get_param(dstPort, "PortNumber");
    end
    lines = layout_item("line", pts, src, sp, dst, dp, name=string(get_param(h, "Name")));
end

function c = colorOf(text)
    text = lower(strtrim(string(text)));
    named = struct("black", [0 0 0], "white", [1 1 1], "red", [1 0 0], "green", [0 1 0], "blue", [0 0 1], ...
        "yellow", [1 1 0], "magenta", [1 0 1], "cyan", [0 1 1], "gray", [0.5 0.5 0.5], "orange", [1 0.5 0], ...
        "darkgreen", [0 0.5 0], "lightblue", [0.5 0.9 1]);
    if isfield(named, text)
        c = named.(text);
    else
        v = sscanf(strrep(strrep(strrep(char(text), "[", " "), "]", " "), ",", " "), "%f")';
        if numel(v) == 3, c = v; else, c = zeros(0, 3); end
    end
end
