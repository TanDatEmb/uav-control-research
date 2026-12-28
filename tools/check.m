function check(root, options)
%CHECK Local quality gate (this repo has no CI). Run before every PR, from the repo root:
%
%       matlab -batch "check"
%
%   startup.m opens the MATLAB Project, which puts tools/ on the path. If no project is open,
%   check opens the one at root itself and closes it again.
%   Steps: (1) forbidden files, (2) static analysis, (3) ICD and data dictionary,
%   (4) truth separation, (5) tests.
%   Step 3 runs the build task dictionary (tools/repo_build_plan.m), which skips when nothing changed. The model file
%   is edited directly and never compared with a build (ADR-0006 D80): tests/modelScheduleTest.m reads it.
%   Step 5 lists the tests skipped for want of a MATLAB Coder or Simulink Coder licence (tools/coder_license.m) with
%   their reason; they do not fail the check. Any other incomplete test fails it.
%   Step 5 runs the tests in worker processes when Parallel Computing Toolbox is there and memory allows
%   (tools/run_tests.m), else in this session.
%   Errors out when any step fails, so `matlab -batch` returns a non-zero exit code.
%   check(Mode="affected") runs only the tests affected by the changes since origin/main: quick feedback on a branch
%   and the related tests of a light PR. It never prints CHECK PASSED; AGENTS.md ("When to run check") says when the
%   full check has to run.
%   check(Mode="quick") runs only the named quick set of tools/quick_tests.m (the fast tests of every module of src/,
%   aimed at 10 minutes): daily feedback, whatever changed. It never prints CHECK PASSED either.
%   A full run writes the wall time of each test, slowest first, to results/test_times.csv below root (issue #352); the
%   other modes write results/test_times_<mode>.csv, so that a short run never overwrites the table of a full one.
%   Nothing is written where git does not ignore that path (a throwaway repo of a test): it would count as a change.
%   check(Workers=1) runs the tests in this session; Workers=n in n worker processes.
%   check(root) checks another repo root (used by tests/checkGateTest.m).
%   Paste the printed output into the PR. Agents without MATLAB must write `check: NOT RUN`.

    arguments
        root = fileparts(fileparts(mfilename("fullpath")))
        options.Mode (1,1) string {mustBeMember(options.Mode, ["full", "affected", "quick"])} = "full"
        options.Workers (1,1) double = NaN
        options.QuickSet (:,1) string = strings(0, 1)   % test files that Mode="quick" runs instead of quick_tests (tests)
    end
    here = dir(root);
    root = string(here(1).folder);   % absolute: openProject changes the current folder
    origPath = path;
    openedRoot = "";
    hasProject = ~isempty(dir(fullfile(root, "*.prj")));
    if hasProject && isempty(matlab.project.rootProject)
        project = openProject(root);
        openedRoot = project.RootFolder;
        try
            cacheFolders = set_cache_folders(root);   % issue #95: only where check opened the project itself
        catch ME
            close(project);
            path(origPath);
            rethrow(ME);
        end
    else
        cacheFolders = [];
    end
    restoreSession = onCleanup(@() restore(openedRoot, origPath, cacheFolders));
    failures = strings(0, 1);

    % 1. Forbidden files tracked by git --------------------------------------------------
    % quotePath=false: without it git quotes non-ASCII names and the patterns below miss them.
    files = strings(0, 1);
    [st, out] = system(sprintf('git -C "%s" -c core.quotePath=false ls-files', root));
    if st ~= 0
        failures(end+1) = "git ls-files failed (is this a git repo?)";
    else
        files = splitlines(string(out));
        files = files(files ~= "");
        bad = regexpi(files, ['(^|/)(slprj|codegen|results|\.buildtool)/|\.mex|' ...
            '\.(slxc|asv|autosave|sldd|mat)$'], 'once', 'forceCellOutput');
        baseline = regexp(files, '^tests/baselines/[^/]+\.mat$', 'once', 'forceCellOutput');
        bad = ~cellfun(@isempty, bad) & cellfun(@isempty, baseline);
        for f = reshape(files(bad), 1, [])
            failures(end+1) = "forbidden tracked file: " + f; %#ok<AGROW>
        end
        for f = reshape(files, 1, [])
            p = fullfile(root, f);
            if isfile(p)
                info = dir(p);
                if info.bytes > 5e6
                    failures(end+1) = sprintf("file > 5 MB: %s (%.1f MB)", f, info.bytes/1e6); %#ok<AGROW>
                end
            end
        end
    end
    fprintf("[1/5] forbidden files ........ %s\n", status(failures));

    % 2. Static analysis -----------------------------------------------------------------
    before = numel(failures);
    dirs = ["src", "icd", "tools", "tests", "config"];
    dirs = dirs(isfolder(fullfile(root, dirs)));
    for d = dirs
        issues = codeIssues(fullfile(root, d)).Issues;
        if ~isempty(issues)
            errs = issues(issues.Severity == "error", :);
            for r = 1:height(errs)
                failures(end+1) = sprintf("%s: %s", errs.FullFilename(r), ...
                    errs.Description(r)); %#ok<AGROW>
            end
        end
    end
    fprintf("[2/5] static analysis ........ %s\n", status(failures(before+1:end)));

    % 3. ICD and dictionary build (icd_buses itself errors on missing units/frame) -------
    before = numel(failures);
    addpath(fullfile(root, "icd"));
    try
        % Without this, a missing file would silently resolve to another icd_buses on the path.
        if ~isfile(fullfile(root, "icd", "icd_buses.m"))
            error("check:noIcd", "icd/icd_buses.m is missing");
        end
        buses = icd_buses();
        names = fieldnames(buses);
        if isempty(names)
            failures(end+1) = "ICD defines no buses";
        end
        for i = 1:numel(names)
            b = buses.(names{i});
            if isempty(b.Elements) || ~contains(string(b.Description), "Ts=")
                failures(end+1) = sprintf("ICD bus %s: no elements or no Ts in description", names{i}); %#ok<AGROW>
            end
        end
    catch ME
        failures(end+1) = "icd_buses failed: " + string(ME.message);
    end
    % A failing project startup file raises no error, so build the dictionary again here.
    built = "no project";
    if hasProject
        [failure, dictionarySkipped] = run_build_task(root, "dictionary");
        if failure ~= ""
            failures(end+1) = "build_dictionary failed: " + failure;
        end
        built = "dictionary " + ran(dictionarySkipped);
    end
    fprintf("[3/5] ICD ..................... %s (%s)\n", status(failures(before+1:end)), built);

    % 4. Truth separation (text scan; the Advisor reviews .slx wiring) --------------------
    % Deny by default (ADR-0001 D10 as amended by ADR-0004): the truth topics are the three *_groundtruth topics and
    % plant_state (bus PlantState). Only the top-level packages +eval and +plant, and the one file
    % +estimator/truthToEstimate.m, may name them in src/ (a real estimator added to +estimator later is not exempt), and
    % +models/firstFlightSchedule.m, which connects truth_publisher with the estimator (Owner 2026-12-22, #97 Q1).
    before = numel(failures);
    truthUsers = ["+eval", "+plant"];
    truthFiles = ["+estimator/truthToEstimate.m", "+models/firstFlightSchedule.m"];
    truthTokens = ["_groundtruth", "plant_state", "PlantState"];
    srcDir = fullfile(root, "src");
    if isfolder(srcDir)
        srcEntries = dir(srcDir);   % canonical absolute path of src/
        mf = dir(fullfile(srcDir, "**", "*.m"));
        for k = 1:numel(mf)
            file = fullfile(mf(k).folder, mf(k).name);
            rel = extractAfter(string(file), strlength(srcEntries(1).folder) + 1);
            rel = replace(rel, filesep, "/");
            top = extractBefore(rel + "/", "/");
            if mf(k).isdir || ismember(top, truthUsers) || ismember(rel, truthFiles)
                continue
            end
            text = fileread(file);
            for token = truthTokens
                if contains(text, token)
                    failures(end+1) = "truth leak: src/" + rel + " references " + token; %#ok<AGROW>
                    break
                end
            end
        end
    end
    fprintf("[4/5] truth separation ....... %s\n", status(failures(before+1:end)));

    % 5. Tests ---------------------------------------------------------------------------
    before = numel(failures);
    testDir = fullfile(root, "tests");
    nRun = 0;
    nTotal = 0;
    timesFile = "";
    if isfolder(testDir)
        addpath(genpath(fullfile(root, "src")));
        timesFile = timesFilePath(root, options.Mode);
        report = run_tests(root, "Mode", options.Mode, "Workers", options.Workers, ...
            "QuickSet", options.QuickSet, "TimesFile", timesFile);
        nRun = report.n_run;
        nTotal = report.n_total;
    end
    if nTotal == 0
        failures(end+1) = "no tests found in tests/";
    elseif ~any(startsWith(files, "tests/") & endsWith(files, ".m"))
        failures(end+1) = "no git-tracked test file under tests/";
    else
        % A test that was never `git add`ed runs here but is missing from the commit.
        testEntries = dir(testDir);
        mf = dir(fullfile(testDir, "**", "*.m"));
        for k = 1:numel(mf)
            file = string(fullfile(mf(k).folder, mf(k).name));
            rel = "tests/" + replace(extractAfter(file, strlength(testEntries(1).folder) + 1), filesep, "/");
            if ~mf(k).isdir && ~ismember(rel, files)
                failures(end+1) = "untracked file under tests/: " + rel; %#ok<AGROW>
            end
        end
        if report.n_failed > 0
            failures(end+1) = sprintf("%d of %d tests failed or incomplete", report.n_failed, nRun);
        end
        for problem = reshape(report.problems, 1, [])
            failures(end+1) = problem; %#ok<AGROW>
        end
    end
    fprintf("[5/5] tests .................. %s (%d run)\n", status(failures(before+1:end)), nRun);
    if nTotal > 0 && report.n_skipped > 0
        % Skipped for want of a Coder licence (coder_license): not a failure, but never silent.
        fprintf("      skipped: %d tests (a missing Coder licence is not a failure)\n", report.n_skipped);
        fprintf("        %s: %s\n", [report.skipped.name, report.skipped.reason]');
    end
    if options.Mode == "affected" && nTotal > 0
        reason = "changed files: " + numel(report.selection.changed);
        if report.selection.all
            reason = "all tests, " + report.selection.reason;
        end
        fprintf("      affected mode: %d of %d tests (%s)\n", nRun, nTotal, reason);
    end

    if options.Mode == "quick" && nTotal > 0
        source = "tools/quick_tests.m";
        if ~isempty(options.QuickSet)
            source = "custom QuickSet";
        end
        fprintf("      quick mode: %d of %d tests (%s)\n", nRun, nTotal, source);
    end
    if nTotal > 0 && nRun > 0 && timesFile ~= ""
        fprintf("      test times: %s (%d tests, slowest first)\n", replace(extractAfter(timesFile, strlength(root) + 1), filesep, "/"), nRun);
    end

    % Summary ----------------------------------------------------------------------------
    if isempty(failures) && options.Mode == "affected"
        fprintf("AFFECTED TESTS OK. This is not the full check: AGENTS.md says when that has to run.\n");
    elseif isempty(failures) && options.Mode == "quick"
        fprintf("QUICK TESTS OK. This is not the full check: AGENTS.md says when that has to run.\n");
    elseif isempty(failures)
        fprintf("CHECK PASSED\n");
    else
        fprintf("CHECK FAILED (%d):\n", numel(failures));
        fprintf("  - %s\n", failures);
        error("check:failed", "Quality gate failed with %d problem(s).", numel(failures));
    end
end

function file = timesFilePath(root, mode)
    % results/test_times.csv for a full run, results/test_times_<mode>.csv for a short one; "" where git does not ignore it.
    name = "test_times.csv";
    if mode ~= "full"
        name = "test_times_" + mode + ".csv";
    end
    file = string(fullfile(root, "results", name));
    status = system(sprintf('git -C "%s" check-ignore -q "results/%s"', root, name));
    if status ~= 0
        file = "";
    end
end

function restore(openedRoot, origPath, cacheFolders)
    % Close only the project check opened (a test may have replaced it), and only then
    % restore the path: closing a project also removes folders the caller had added.
    project = matlab.project.rootProject;
    if ~isempty(project) && project.RootFolder == openedRoot
        close(project);
    end
    if ~isempty(cacheFolders)   % the built-in call (tools/ may be off the path now); it changes the path, so before:
        Simulink.fileGenControl("set", "CacheFolder", cacheFolders.CacheFolder, ...
            "CodeGenFolder", cacheFolders.CodeGenFolder, "createDir", true);
    end
    path(origPath);
end

function s = status(f)
    if isempty(f), s = "OK"; else, s = "FAIL"; end
end

function s = ran(skipped)
    if skipped, s = "unchanged"; else, s = "run"; end
end
