function report = run_tests(root, options)
%RUN_TESTS Run the tests of the repo at root, all or only the affected ones, serial or parallel (issue #100, D69).
%   report = run_tests(root) runs every test below tests/. Options:
%     Mode     "full" (default), "affected" or "quick". "affected": only the test files tools/affected_tests.m selects
%              against origin/main; it is for work on a branch, the full suite runs before a merge. "quick": only the
%              named quick set of tools/quick_tests.m, the same files whatever changed (issue #352).
%     QuickSet string column of test files ("tests/fooTest.m") that "quick" runs instead of tools/quick_tests.m (tests).
%     TimesFile  path of a CSV file that gets the wall time of every test run, slowest first ("" = none, the default):
%              columns name, file, duration_s, failed, skipped.
%     Workers  number of worker processes; 1 runs everything in this session. Default: tools/test_workers.m, which
%              gives 1 without Parallel Computing Toolbox and otherwise what the free memory allows.
%   In parallel every test file runs whole on one worker, files that take longest first, each worker with its own
%   Simulink cache folder. The files in Alone run afterwards in this session with the workers gone: they compare wall
%   clocks, open and close the project, open a pool, or check that nobody writes to the repo.
%   modelRebuildTest runs first, in this session or on the first worker to start (issue #389): it needs a session that ran no
%   model test before it, see the comment at First below.
%   The run in worker processes has its own test, tools/dev/poolTest.m: "buildtool pool" after a change here.
%   report fields:
%     n_total   tests in the suite          n_run   tests run      n_failed   failed or incomplete tests
%     n_skipped tests skipped for want of a Coder licence (issue #111): not failed, listed in skipped
%     skipped   table: name, file, reason (the text coder_license gives); any other incomplete test is failed
%     workers   worker processes used       problems   string column, faults of the run itself (a lost worker)
%     tests     table: name, file, failed (failed or incomplete), duration_s, skipped (reason, "" when not skipped)
%     selection result of affected_tests ([] in full mode)
    arguments
        root (1,1) string
        options.Mode (1,1) string {mustBeMember(options.Mode, ["full", "affected", "quick"])} = "full"
        options.Workers (1,1) double = NaN
        options.QuickSet (:,1) string = strings(0, 1)
        options.TimesFile (1,1) string = ""
    end
    if ~isnan(options.Workers) && ~(options.Workers >= 1 && options.Workers == fix(options.Workers) && isfinite(options.Workers))
        error("run_tests:workers", "Workers is %g, not a whole number from 1.", options.Workers);
    end
    here = dir(root);
    root = string(here(1).folder);   % absolute, without a trailing separator: test files are named relative to it
    Alone = ["buildPlanTest", "forEachRotorSpikeTest", "projectTest", "runExperimentTest", "runTestsTest"];
    % Runs before every other file, on a worker that has run nothing: it counts the build files of a new cache folder, and a
    % session that ran a model test earlier keeps the JIT engines of the blocks in memory and writes fewer (issue #389).
    First = "modelRebuildTest";
    LongestFirst = ["firstFlightAcceptanceTest", "modelEquivalenceTest", "plantGroundContactTest", "modelBuildTest"];

    suite = testsuite(fullfile(root, "tests"), "IncludeSubfolders", true);
    report = struct("n_total", numel(suite), "n_run", 0, "n_failed", 0, "n_skipped", 0, "workers", 1, ...
        "problems", strings(0, 1), "tests", emptyTests(), "selection", [], ...
        "skipped", table(strings(0, 1), strings(0, 1), strings(0, 1), 'VariableNames', {'name', 'file', 'reason'}));
    if isempty(suite)
        return
    end
    file = arrayfun(@(t) testFile(root, t), suite(:));
    if options.Mode == "affected"
        report.selection = affected_tests(root);
        if ~report.selection.all
            keep = ismember(file, report.selection.files);
            suite = suite(keep);
            file = file(keep);
        end
        if isempty(suite)
            return
        end
    elseif options.Mode == "quick"
        quick = options.QuickSet;
        if isempty(quick)
            quick = quick_tests().file;
        end
        report.selection = struct("files", quick, "all", false, "reason", "", "changed", strings(0, 1));
        keep = ismember(file, quick);
        missing = setdiff(quick, file);
        if ~isempty(missing)
            error("run_tests:quickMissing", "The quick set names test files that have no test: %s", strjoin(missing, ", "));
        end
        suite = suite(keep);
        file = file(keep);
        if isempty(suite)
            return
        end
    end

    [~, name] = fileparts(file);
    order = [find(ismember(name, First)); find(~ismember(name, First))];   % stable: the others keep their order
    suite = suite(order);
    file = file(order);
    name = name(order);
    alone = ismember(name, Alone);
    workers = options.Workers;
    if isnan(workers)
        workers = test_workers(numel(unique(file(~alone))));
    end
    if workers < 2 || all(alone)
        parts = {resultTable(run(recordingRunner(), suite))};
    else
        [parts, report.workers] = runOnWorkers(root, suite(~alone), file(~alone), workers, LongestFirst, First);
        if any(alone)
            parts{end + 1} = resultTable(run(recordingRunner(), suite(alone)));
        end
    end
    % Every selected test ran exactly once, whatever the workers did.
    [tests, report.problems] = merge_test_results(string({suite.Name}'), file, parts);
    report.tests = tests;
    report.n_run = height(tests);
    report.n_failed = nnz(tests.failed);
    skipped = tests(tests.skipped ~= "", :);
    report.skipped = table(skipped.name, skipped.file, skipped.skipped, 'VariableNames', {'name', 'file', 'reason'});
    report.n_skipped = height(skipped);
    printSlowest(tests);
    if options.TimesFile ~= ""
        writeTimes(tests, options.TimesFile);
    end
end

function writeTimes(tests, timesFile)
    % Every test run, slowest first; ties keep the order of the run so that the file is stable.
    sorted = sortrows(tests(:, ["name", "file", "duration_s", "failed", "skipped"]), "duration_s", "descend", "MissingPlacement", "last");
    folder = fileparts(timesFile);
    if folder ~= "" && ~isfolder(folder)
        mkdir(folder);
    end
    writetable(sorted, timesFile);
end

function [parts, workers] = runOnWorkers(root, suite, file, workers, longestFirst, first)
    pool = parpool("Processes", workers);
    workers = pool.NumWorkers;
    base = string(Simulink.fileGenControl("get", "CacheFolder"));
    if base == "" || base == string(pwd) || base == root || startsWith(base, root + filesep)
        base = string(tempname);   % no cache folder set: never build into the repo
        cleaner = onCleanup(@() closePool(pool, base));
    else
        cleaner = onCleanup(@() closePool(pool, ""));
    end
    prepareWorkers(root, path, base);

    files = unique(file);
    [~, name] = fileparts(files);
    [~, rank] = ismember(name, longestFirst);
    rank(rank == 0) = Inf;
    rank(ismember(name, first)) = -1;   % the first futures start on workers that have run nothing
    [~, order] = sort(rank);
    files = files(order);
    futures(1:numel(files)) = parallel.FevalFuture;
    for k = 1:numel(files)   % the pool starts them in this order
        futures(k) = parfeval(pool, @runFile, 1, suite(file == files(k)));
    end
    parts = cell(1, numel(files));
    for k = 1:numel(files)
        wait(futures(k));
        fprintf("%s", futures(k).Diary);
        if isempty(futures(k).Error)
            parts{k} = fetchOutputs(futures(k));
        else
            parts{k} = files(k) + " did not finish on its worker: " + string(futures(k).Error.message);
        end
    end
end

function closePool(pool, temporaryFolder)
    delete(pool);   % first: the workers use the folder
    if temporaryFolder ~= "" && isfolder(temporaryFolder)
        rmdir(temporaryFolder, "s");
    end
end

function prepareWorkers(root, clientPath, base)
    noCoder = getenv("UCR_NO_CODER");
    % Same path and folder as this session and a cache folder of its own, kept between runs so the next one starts
    % warm. MATLAB opens the session's project on every worker when the pool starts (build_dictionary does nothing
    % there): close it, the path is enough.
    spmd
        project = matlab.project.rootProject;
        if ~isempty(project)
            close(project);
        end
        path(clientPath);
        cd(root);
        setenv("UCR_NO_CODER", noCoder);   % as the client has it now, not as it was when the worker started
        own = char(fullfile(base, "workers", "w" + spmdIndex));
        Simulink.fileGenControl("set", "CacheFolder", own, "CodeGenFolder", own, "createDir", true);
    end
end

function tests = runFile(suite)
    tests = resultTable(run(recordingRunner(), suite));
end

function runner = recordingRunner()
    % The text of a failed assumption is in the result only when the runner records diagnostics.
    runner = testrunner("textoutput");
    runner.addPlugin(matlab.unittest.plugins.DiagnosticsRecordingPlugin);
end

function tests = resultTable(results)
    % failed: a failure, or an incomplete test unless it was skipped for want of a Coder licence (reason in skipped).
    results = results(:);
    skipped = strings(numel(results), 1);
    for k = 1:numel(results)
        if results(k).Incomplete && ~results(k).Failed
            skipped(k) = licenceReason(results(k));
        end
    end
    tests = table(string({results.Name}'), ([results.Failed]' | [results.Incomplete]') & skipped == "", ...
        [results.Duration]', skipped, 'VariableNames', {'name', 'failed', 'duration_s', 'skipped'});
end

function reason = licenceReason(result)
    % The reason of a test that filtered itself only by coder_license assumptions, else "". Every assumption that
    % failed must carry the prefix: one other reason makes the test a failure.
    reason = "";
    if ~isfield(result.Details, "DiagnosticRecord")
        return
    end
    [~, prefix] = coder_license("prefix");
    texts = strings(0, 1);
    for record = reshape(result.Details.DiagnosticRecord, 1, [])
        if record.Event == "AssumptionFailed"
            diagnostic = string({record.TestDiagnosticResults.DiagnosticText});
            if isempty(diagnostic)
                diagnostic = "";
            end
            texts = [texts; reshape(diagnostic, [], 1)]; %#ok<AGROW>
        end
    end
    % A bare prefix without a product is no reason either.
    if ~isempty(texts) && all(startsWith(texts, prefix) & strlength(strtrim(erase(texts, prefix))) > 0)
        reason = strjoin(unique(texts), "; ");
    end
end

function tests = emptyTests()
    tests = table(strings(0, 1), strings(0, 1), false(0, 1), zeros(0, 1), strings(0, 1), ...
        'VariableNames', {'name', 'file', 'failed', 'duration_s', 'skipped'});
end

function file = testFile(root, test)
    % "tests/+pkg/fooTest.m" of a suite element, from its name "pkg.fooTest/method(parameter=x)".
    parts = split(regexp(string(test.Name), "^[\w.]+", "match", "once"), ".");
    parts(1:end - 1) = "+" + parts(1:end - 1);
    file = string(fullfile(test.BaseFolder, strjoin(parts, filesep) + ".m"));
    if ~startsWith(file, root + filesep)
        error("run_tests:outside", "%s is not below %s.", file, root);
    end
    file = replace(extractAfter(file, strlength(root) + 1), filesep, "/");
end

function printSlowest(tests)
    % Test time without class setup: MATLAB reports the setup of a class in no result.
    [file, ~, group] = unique(tests.file);
    seconds = accumarray(group, tests.duration_s, [numel(file), 1]);
    [seconds, order] = sort(seconds, "descend");
    order = order(1:min(10, end));
    fprintf("Slowest test files: %s\n", strjoin(compose("%s %.0f s", file(order), seconds(1:numel(order))), ", "));
    slow = sortrows(tests, "duration_s", "descend");
    slow = slow(1:min(15, end), :);
    fprintf("Slowest tests (of %.0f s in all):\n", sum(tests.duration_s));
    fprintf("%s", compose("  %6.1f s  %s\n", slow.duration_s, slow.name));
end
