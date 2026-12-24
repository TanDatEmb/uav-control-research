function [plan, skipped] = layout_align(page, options)
%LAYOUT_ALIGN Arithmetic of the canvas layout of ADR-0008 for one page: target boxes and tags level with their ports (#243).
%   plan = layout_align(page) lists the Position changes that put the tags of a page where ADR-0008 wants them. Nothing is
%   changed: it only prints the set_param lines it would run. layout_align(page, Apply=true) runs them. The hand layout
%   stays the source; the helper does the arithmetic and each tidy PR shows the page before and after.
%   page    a loaded model or the path of a subsystem (char or string).
%   Target  a *_blocks.csv of the approved drawings (columns page, name, type, l, t, r, b, kind, port, x, y; one row per
%           block with kind none and one per port with kind in or out). Its boxes become the Position of the blocks of
%           the same name, and its port rows say where the ports will be. Without Target blocks keep their size.
%   TargetPage  the page column to read from Target; default the page itself.
%   Apply   false (default): change nothing. true: set the positions. The model is not saved.
%   Verbose print the set_param lines (default true).
%   Rules, with the id of ADR-0008 they follow (the lint of #242 is the test):
%     box     the Position of a block named in Target (A2, A8).
%     level   a From, Inport or Rate Transition that feeds a block input is level with the port, its right edge 40 px
%             left of the block (A3, A7); a From that feeds a Rate Transition follows the Rate Transition.
%     pitch   a Goto, Outport, Terminator or Unit Delay that is read from an output sits 0, 25, 50 or 75 px under its
%             port, in the order of their tops, the left edge 60 px right of the block (A4, A5, A9).
%   Tag edges land on multiples of 5 (A8): the width stays unless that is needed. A tag read by several blocks (W4), more
%   than four items on one output and Target blocks missing from the page are left alone and listed in skipped.
%   plan    table Block, Old, New (1x4 Position), Rule: one row per block that has to move.
%   skipped table Block, Reason.
    arguments
        page (1,1) string
        options.Target (1,1) string = ""
        options.TargetPage (1,1) string = ""
        options.Apply (1,1) logical = false
        options.Verbose (1,1) logical = true
    end
    if getSimulinkBlockHandle(char(page)) == -1 && ~bdIsLoaded(char(page))
        error("layout_align:page", "%s is not a loaded model or a subsystem of one", page);
    end
    if options.Target ~= "" && ~isfile(options.Target)
        error("layout_align:target", "target file %s not found", options.Target);
    end
    blocks = reshape(find_system(char(page), "SearchDepth", 1, "LookUnderMasks", "none", "FollowLinks", "off", ...
        "Type", "Block"), 1, []);
    blocks(strcmp(string(blocks), page)) = [];
    handles = zeros(1, numel(blocks));
    for k = 1:numel(blocks)
        handles(k) = get_param(blocks{k}, "Handle");
    end
    state = struct("old", containers.Map("KeyType", "double", "ValueType", "any"), ...
        "new", containers.Map("KeyType", "double", "ValueType", "any"), ...
        "rule", containers.Map("KeyType", "double", "ValueType", "any"), ...
        "csvPorts", containers.Map("KeyType", "double", "ValueType", "any"), ...
        "boxed", zeros(1, 0));
    for h = handles
        state.old(h) = get_param(h, "Position");
        state.new(h) = state.old(h);
    end
    skipped = table(strings(0, 1), strings(0, 1), VariableNames=["Block", "Reason"]);
    if options.Target ~= ""
        [state, skipped] = applyTarget(state, skipped, handles, page, options);
    end
    types = arrayfun(@(h) string(get_param(h, "BlockType")), handles);
    inputTags = ["From", "Inport", "RateTransition"];
    outputTags = ["Goto", "Outport", "Terminator", "UnitDelay"];
    functional = handles(~ismember(types, [inputTags, outputTags]));
    for h = functional
        [state, skipped] = placeInputs(state, skipped, h, inputTags);
    end
    for h = functional
        [state, skipped] = placeOutputs(state, skipped, h, outputTags);
    end
    plan = table(strings(0, 1), zeros(0, 4), zeros(0, 4), strings(0, 1), VariableNames=["Block", "Old", "New", "Rule"]);
    for h = handles
        if ~isequal(state.old(h), state.new(h))
            plan(end + 1, :) = {string(get_param(h, "Name")), state.old(h), state.new(h), state.rule(h)}; %#ok<AGROW>
        end
    end
    for h = handles
        if ~isequal(state.old(h), state.new(h))
            path = strrep(getfullname(h), "'", "''");
            if options.Verbose
                fprintf("set_param('%s', 'Position', %s)\n", path, mat2str(state.new(h)));
            end
            if options.Apply
                set_param(h, "Position", state.new(h));
            end
        end
    end
    if options.Verbose
        if options.Apply
            fprintf("%% layout_align: %d blocks moved on %s; the model is not saved\n", height(plan), page);
        else
            fprintf("%% layout_align: dry run, %d blocks would move on %s; Apply=true sets them\n", height(plan), page);
        end
    end
end

function [state, skipped] = applyTarget(state, skipped, handles, page, options)
    % Boxes and port rows of Target for this page.
    T = readtable(options.Target, TextType="string");
    need = ["page", "name", "l", "t", "r", "b", "kind", "port", "x", "y"];
    if ~all(ismember(need, string(T.Properties.VariableNames)))
        error("layout_align:target", "%s lacks one of the columns %s", options.Target, strjoin(need, ", "));
    end
    targetPage = options.TargetPage;
    if targetPage == ""
        targetPage = page;
    end
    T = T(T.page == targetPage, :);
    names = arrayfun(@(h) string(get_param(h, "Name")), handles);
    for name = unique(T.name, "stable")'
        rows = T(T.name == name, :);
        h = handles(names == name);
        if isempty(h)
            skipped(end + 1, :) = {name, "block not on the page"}; %#ok<AGROW>
            continue
        end
        box = rows(rows.kind == "none", :);
        state.new(h) = [box.l(1) box.t(1) box.r(1) box.b(1)];
        state.rule(h) = "box";
        state.boxed(end + 1) = h;
        ports = struct("in", nan(1, 0), "out", nan(1, 0));
        for side = ["in", "out"]
            r = rows(rows.kind == side, :);
            ports.(side)(r.port) = r.y;
        end
        state.csvPorts(h) = ports;
    end
end

function [state, skipped] = placeInputs(state, skipped, anchor, inputTags)
    % Sources of the inputs of a block that are tags: level with the port, 40 px left. A Rate Transition is an anchor too.
    ports = get_param(anchor, "PortHandles");
    for k = 1:numel(ports.Inport)
        line = get_param(ports.Inport(k), "Line");
        if line == -1
            continue
        end
        src = get_param(line, "SrcBlockHandle");
        if src == -1 || ~isKey(state.new, src) || ~ismember(string(get_param(src, "BlockType")), inputTags) ...
                || ismember(src, state.boxed)
            continue
        end
        srcPort = get_param(line, "SrcPortHandle");
        if numel(get_param(get_param(srcPort, "Line"), "DstBlockHandle")) > 1
            skipped(end + 1, :) = {string(get_param(src, "Name")), "read by several readers (W4)"}; %#ok<AGROW>
            continue
        end
        pos = state.new(src);
        w = pos(3) - pos(1);
        h = pos(4) - pos(2);
        anchorPos = state.new(anchor);
        right = 5 * round((anchorPos(1) - 40) / 5);
        left = 5 * round((right - w) / 5);
        top = round(portY(state, anchor, "in", k) - h / 2);
        state.new(src) = [left top right top + h];
        state.rule(src) = "level";
        if string(get_param(src, "BlockType")) == "RateTransition"
            [state, skipped] = placeInputs(state, skipped, src, inputTags);
        end
    end
end

function [state, skipped] = placeOutputs(state, skipped, anchor, outputTags)
    % Items read from the outputs of a block: 0, 25, 50, 75 px under the port, 60 px right of the block.
    ports = get_param(anchor, "PortHandles");
    for k = 1:numel(ports.Outport)
        line = get_param(ports.Outport(k), "Line");
        if line == -1
            continue
        end
        dst = reshape(get_param(line, "DstBlockHandle"), 1, []);
        items = dst(arrayfun(@(d) isKey(state.new, d) && ismember(string(get_param(d, "BlockType")), outputTags) ...
            && ~ismember(d, state.boxed), dst));
        if isempty(items)
            continue
        end
        tops = zeros(size(items));
        for j = 1:numel(items)
            was = state.old(items(j));
            tops(j) = was(2);
        end
        [~, order] = sort(tops);
        items = items(order);
        for j = 1:numel(items)
            item = items(j);
            if j > 4
                skipped(end + 1, :) = {string(get_param(item, "Name")), "more than four items on one output"}; %#ok<AGROW>
                continue
            end
            pos = state.new(item);
            w = pos(3) - pos(1);
            h = pos(4) - pos(2);
            anchorPos = state.new(anchor);
            left = 5 * round((anchorPos(3) + 60) / 5);
            right = 5 * round((left + w) / 5);
            top = round(portY(state, anchor, "out", k) + 25 * (j - 1) - h / 2);
            state.new(item) = [left top right top + h];
            state.rule(item) = "pitch";
        end
    end
end

function y = portY(state, block, side, index)
    % Where a port of block will be: from the target rows if it has them, else where it is, moved with the block.
    if isKey(state.csvPorts, block)
        ports = state.csvPorts(block);
        if side == "in", column = ports.in; else, column = ports.out; end
        if index <= numel(column) && ~isnan(column(index))
            y = column(index);
            return
        end
    end
    handles = get_param(block, "PortHandles");
    if side == "in", port = handles.Inport(index); else, port = handles.Outport(index); end
    position = get_param(port, "Position");
    now = state.new(block);
    was = state.old(block);
    y = position(2) + now(2) - was(2);
end
