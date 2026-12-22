function selection = affected_tests(root, base)
%AFFECTED_TESTS Test files whose dependencies changed since the branch left base (issue #100, ADR-0006 D69).
%   selection = affected_tests(root, base) compares the working tree of the repo at root (committed, staged, unstaged and
%   new files) with the merge base of HEAD and base (default "origin/main") and returns a struct:
%     files    string column, test files ("tests/fooTest.m") to run
%     all      true when every test has to run; reason says why (else "")
%     changed  string column, the changed files
%   The dependencies come from the text of the files, not from MATLAB's analysis, which misses function names inside
%   strings (the MATLAB Function blocks of tools/build_first_flight_model.m, evalc, feval of a profile name). A file
%   depends on every repo file whose name it contains outside comments:
%     package function      "pkg.name", or the bare name in the same folder or after import pkg
%     private function      the bare name in the folder above or in the private folder
%     any other file        the bare name; for a .m file named by one plain word (check) only a use as a
%                           call or value, a handle or the quoted name
%     test class fooTest    fooTest.name, fooTest(...), @fooTest or a subclass, not its name in a list
%     models/x.slx          depends on every tools/build_*.m script
%     dir(fullfile(root, "folder", <a wildcard>))   depends on every file below that folder
%     git ls-files, or any other dir with a wildcard   depends on the whole repo: runs on every change
%   Too many matches only cost time. A name or folder put together at run time and a dir without a
%   wildcard are missed: the full check before the merge covers it.
%   Every test runs when the base is unknown, or when a changed file is not mapped by these rules: the gate itself, the
%   project and startup files, a data file nobody names.
    if nargin < 2
        base = "origin/main";
    end
    selection = struct("files", strings(0, 1), "all", false, "reason", "", "changed", strings(0, 1));
    [ok, forkPoint] = git(root, sprintf('merge-base "%s" HEAD', base));
    if ~ok
        selection.all = true;
        selection.reason = "no merge base with " + base;
        return
    end
    [okDiff, changed] = git(root, "diff --name-only --no-renames " + forkPoint(1));
    [okNew, untracked] = git(root, "ls-files --others --exclude-standard");
    [okTracked, tracked] = git(root, "ls-files");
    if ~(okDiff && okNew && okTracked)
        selection.all = true;
        selection.reason = "git failed";
        return
    end
    selection.changed = unique([changed; untracked]);
    if isempty(selection.changed)
        return
    end

    % A deleted file stays a node: a test that still names it has to run (and fail).
    files = unique([tracked; selection.changed]);
    files = files(~cellfun(@isempty, regexp(files, '^(src|config|icd|tools|tests|models)/', "once", "forceCellOutput")));
    [needs, wholeRepo] = dependencies(root, files);

    unmapped = selection.changed(arrayfun(@(f) isUnmapped(f, files, needs), selection.changed));
    if ~isempty(unmapped)
        selection.all = true;
        selection.reason = "changed: " + strjoin(unmapped, ", ");
        return
    end
    reach = needs | logical(eye(numel(files)));
    while true   % transitive closure by repeated squaring
        next = double(reach) * double(reach) > 0;
        if isequal(next, reach), break, end
        reach = next;
    end
    hit = any(reach(:, ismember(files, selection.changed)), 2) | any(reach(:, wholeRepo), 2);
    exists = arrayfun(@(f) isfile(fullfile(root, f)), files);
    selection.files = files(hit & exists & startsWith(files, "tests/") & endsWith(files, ".m"));
end

function tf = isUnmapped(file, files, needs)
    if ismember(file, [gateFiles(), "tools/build_dictionary.m"]) || contains(file, "/@")   % no rule for class folders
        tf = true;
    elseif endsWith(file, ".md") || file == "LICENSE" || startsWith(file, [".github/", ".githooks/"])
        tf = false;   % text for people
    elseif ismember(file, files)
        tf = ~endsWith(file, ".m") && ~any(needs(:, files == file));   % data file nobody names
    else
        tf = true;
    end
end

function files = gateFiles()
    % A change here runs every test. They work on the root they are given, a throwaway repo in the tests, so a test that
    % calls check needs these files but not the dictionary and model they build in this repo
    % (buildPlanTest covers that), nor the developer jobs, which check never runs.
    files = ["buildfile.m", "tools/check.m", "tools/run_tests.m", "tools/affected_tests.m", "tools/repo_build_plan.m", ...
        "tools/run_build_task.m", "tools/merge_test_results.m", "tools/test_workers.m", "tools/set_cache_folders.m"];
end

function [needs, wholeRepo] = dependencies(root, files)
    % needs(i, j): files(i) names files(j). wholeRepo(i): files(i) looks at the whole repo.
    n = numel(files);
    text = strings(n, 1);
    for i = 1:n
        text(i) = codeText(root, files(i));
    end
    words = arrayfun(@(t) unique(string(regexp(t, '\w+', 'match'))), text, "UniformOutput", false);
    folder = string(arrayfun(@(f) string(fileparts(f)), files));
    needs = false(n);
    needs(endsWith(files, ".slx"), startsWith(files, "tools/build_") & endsWith(files, ".m")) = true;
    for j = 1:n
        [parent, name] = fileparts(files(j));
        for i = find(cellfun(@(w) any(w == name), words))'
            needs(i, j) = needs(i, j) || names(text(i), folder(i), string(parent), string(name), endsWith(files(j), ".m"));
        end
    end
    scanner = ~ismember(files, gateFiles());
    built = ["tools/build_dictionary.m", "tools/build_first_flight_model.m", "models/uav_first_flight.slx"];
    needs(~scanner, ismember(files, built) | startsWith(files, "tools/dev/")) = false;
    wholeRepo = scanner & contains(text, "ls-files");
    needs(scanner & contains(text, "model_data"), files == "tools/build_dictionary.m") = true;   % generated, so not in files
    for i = find(scanner & contains(text, "dir("))'
        calls = regexp(regexprep(text(i), "\.\.\.[^\n]*\n", " "), '(?<!\w)dir\(', 'split');
        for call = extractBefore(calls(2:end) + ";", characterListPattern(";" + newline))   % the arguments
            wild = tokens(call, "[""']([^""']*\*[^""']*)[""']");
            if ~any(arrayfun(@(w) canMatch(w, files), wild))
                continue   % no wildcard, or only an extension no tracked file has (generated C code)
            end
            below = tokens(regexp(call, "^\s*fullfile\([^*]*(?=[""']\*)", 'match', 'once'), "[""']([^""']+)[""']");
            inside = startsWith(files, strjoin([below, ""], "/"));
            needs(i, :) = needs(i, :) | (inside' & ~isempty(below));
            wholeRepo(i) = wholeRepo(i) || isempty(below) || ~any(inside);   % a folder these rules cannot tell
        end
    end
end

function tf = canMatch(wildcard, files)
    [~, ~, extension] = fileparts(wildcard);
    tf = extension == "" || contains(extension, "*") || any(endsWith(files, extension));
end

function found = tokens(text, pattern)
    % First token of every match, string row (empty when there is none).
    if ismissing(text), text = ""; end
    found = regexp(text, pattern, 'tokens');
    found = reshape(string([found{:}]), 1, []);
end

function tf = names(text, folder, parent, name, isCode)
    % text (of a file in folder) contains the word name: does it mean the file parent/name?
    packages = string(regexp(parent, '(?<=\+)\w+', 'match'));
    if endsWith(parent, "/private")
        tf = folder == parent || folder == extractBefore(parent, strlength(parent) - strlength("/private") + 1);
    elseif ~isempty(packages)
        qualified = regexptranslate("escape", strjoin([packages, name], "."));
        tf = folder == parent || ~isempty(regexp(text, "(?<!\w)" + qualified + "(?!\w)", "once")) ...
            || ~isempty(regexp(text, "\<import\>[^\n]*\<" + packages(1) + "\.", "once"));
    elseif startsWith(parent, "tests") && endsWith(name, "Test")   % a list of test names does not use the tests
        tf = ~isempty(regexp(text, "(?<!\w)" + name + "[.(]|[@?]" + name + "(?!\w)|<[^\n]*\<" + name + "\>", "once"));
    elseif isCode && ~isempty(regexp(name, '^[a-z]+$', "once"))
        tf = ~isempty(regexp(text, "(?<![\w.])" + name + "\s*([;,()%\n]|$)|@" + name + "(?!\w)|[""']" + name ...
            + "[""']", "once"));
    else
        tf = true;
    end
end

function text = codeText(root, file)
    % Text of a .m file without comments; "" for any other or a deleted file.
    text = "";
    if endsWith(file, ".m") && isfile(fullfile(root, file))
        lines = splitlines(string(fileread(fullfile(root, file))));
        lines = lines(~startsWith(strip(lines, "left"), "%"));
        text = strjoin(regexprep(lines, "\s%[^""']*$", ""), newline);   % a quote after the %: it may be in a string
    end
end

function [ok, lines] = git(root, args)
    % --no-pager: system() gives git a terminal, so git diff would wait in a pager.
    [status, out] = system(sprintf('git --no-pager -C "%s" -c core.quotePath=false %s', root, args));
    ok = status == 0;
    lines = splitlines(string(out));
    lines = lines(lines ~= "");
end
