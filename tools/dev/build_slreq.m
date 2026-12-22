function file = build_slreq(folder)
%BUILD_SLREQ Requirement set of docs/requirements.csv with links to the tests, for the Requirements Editor (issue #99).
%   file = build_slreq() writes results/requirements/first_flight.slreqx and one link file per test file (.slmx) into the same
%   folder; build_slreq(folder) uses another one. Generated, never committed: docs/requirements.csv and the TestTags are the
%   source, tools/trace_report.m is the report used in review (ADR-0006 D62). An existing set in the folder is replaced.
%   Each row becomes a requirement (Id, Summary = text, Description = limit, cases and source); each test method tagged with its
%   ID gets a link of type Verify from the lines of the method. Not run by check: needs Requirements Toolbox.
%   To open it with its links: addpath(folder) first, then slreq.load(file); off the path the links stay unloaded.
%   The rows are added with slreq.add because slreq.import cannot read a csv file on Linux.
%   Error id: build_slreq:method (a tagged test method or its end is not found in its file).
    root = string(fileparts(fileparts(fileparts(mfilename("fullpath")))));
    if nargin < 1
        folder = fullfile(root, "results", "requirements");
    end
    folder = string(folder);
    if ~isfolder(folder)
        mkdir(folder);
    end
    slreq.clear();   % closes the sets and links loaded in this session
    file = fullfile(folder, "first_flight.slreqx");
    for old = [dir(file); dir(fullfile(folder, "*.slmx"))]'
        delete(fullfile(old.folder, old.name));
    end

    rows = readtable(fullfile(root, "docs", "requirements.csv"), "TextType", "string", "Delimiter", ",");
    set = slreq.new(file);
    requirement = dictionary();
    for k = 1:height(rows)
        r = rows(k, :);
        requirement(r.id) = add(set, "Id", r.id, "Summary", r.text, "Description", ...
            sprintf("%s %s %g %s. Cases: %s. Source: %s.", r.metric, r.side, r.limit, r.unit, r.cases, r.source));
    end
    save(set);

    originalPath = path;
    restorePath = onCleanup(@() path(originalPath));
    addpath(genpath(fullfile(root, "tests")));   % which finds the test classes
    suite = matlab.unittest.TestSuite.fromFolder(fullfile(root, "tests"), "IncludingSubfolders", true);
    done = strings(0, 1);   % one range per method: ranges of one file must not overlap
    nLinks = 0;
    for t = reshape(suite, 1, [])
        ids = string(t.Tags);
        ids = ids(ismember(ids, rows.id));
        method = string(t.TestClass) + "/" + string(t.ProcedureName);
        if isempty(ids) || ismember(method, done)
            continue
        end
        done(end + 1) = method; %#ok<AGROW>
        source = string(which(t.TestClass));
        range = slreq.createTextRange(source, methodLines(source, string(t.ProcedureName)));
        for id = reshape(ids, 1, [])
            link = slreq.createLink(range, requirement(id));
            link.Type = "Verify";
            nLinks = nLinks + 1;
        end
    end
    for links = reshape(slreq.find("Type", "LinkSet"), 1, [])
        [~, name] = fileparts(links.Artifact);
        save(links, fullfile(folder, name + ".slmx"));   % not next to the test file
    end
    save(set);
    fprintf("%s: %d requirements, %d links from %d test methods\n", file, height(rows), nLinks, numel(done));
end

function range = methodLines(file, name)
    % [first last] line of a test method (no outputs): from its function line to the end at the same indentation.
    text = readlines(file);
    starts = regexp(text, "^\s*function\s+" + name + "\>", "once", "forceCellOutput");
    first = find(~cellfun(@isempty, starts), 1);
    if isempty(first)
        error("build_slreq:method", "no method %s in %s.", name, file);
    end
    indent = extractBefore(text(first), "function");
    ends = regexp(text(first + 1:end), "^" + indent + "end\>", "once", "forceCellOutput");
    last = first + find(~cellfun(@isempty, ends), 1);
    if isempty(last)
        error("build_slreq:method", "no end of method %s in %s.", name, file);
    end
    range = [first last];
end
