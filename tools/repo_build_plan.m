function plan = repo_build_plan(plan)
%REPO_BUILD_PLAN Add the build tasks of the repo to an empty buildplan at its root, used by buildfile.m and by check (issue #100, ADR-0006 D40, D67).
%   dictionary  model_data.sldd from icd/ and config/ (tools/build_dictionary.m). Skipped when nothing changed.
%               Project startup writes the file anew, so the first run after opening the project builds it once more.
%   test        the full test suite; buildtool test(Mode="affected") runs only the affected tests. Never skipped.
%   pool        developer job: the tests in two worker processes (tools/dev/poolTest.m, Parallel Computing Toolbox).
%               Run it after a change in run_tests, test_workers, merge_test_results or build_dictionary.
%   coverage, advisor  developer jobs outside check (Simulink Coverage, Simulink Check), output in results/.
%   buildtool keeps its record of the last run in the git-ignored folder .buildtool/.
    plan("dictionary") = matlab.buildtool.Task( ...
        "Description", "Generate model_data.sldd from icd/ and config/", ...
        "Actions", @dictionaryAction, ...
        "Inputs", ["icd/**/*.m", "config/**/*.m", "src/**/*.m", "tools/build_dictionary.m"], ...
        "Outputs", "model_data.sldd");
    plan("test") = matlab.buildtool.Task( ...
        "Description", "Run the tests (Mode=""full"" or ""affected"")", ...
        "Dependencies", "dictionary", ...
        "Actions", @testAction);
    plan("pool") = matlab.buildtool.Task( ...
        "Description", "Developer job: test the run in worker processes", ...
        "Dependencies", "dictionary", ...
        "Actions", @poolAction);
    plan("coverage") = matlab.buildtool.Task( ...
        "Description", "Developer job: model coverage of the campaign cases into results/coverage", ...
        "Dependencies", "dictionary", ...
        "Actions", @coverageAction);
    plan("advisor") = matlab.buildtool.Task( ...
        "Description", "Developer job: Model Advisor MAB report into results/model_advisor", ...
        "Dependencies", "dictionary", ...
        "Actions", @advisorAction);
    plan.DefaultTasks = "dictionary";
end

function dictionaryAction(context)
    lastwarn("");
    build_dictionary(context.Plan.RootFolder);
    if string(lastwarn) ~= ""
        error("repo_build_plan:dictionaryWarned", "build_dictionary warned: %s", lastwarn);
    end
end

function testAction(context, options)
    arguments
        context
        options.Mode (1,1) string = "full"
    end
    report = run_tests(context.Plan.RootFolder, "Mode", options.Mode);
    if options.Mode == "affected"
        fprintf("Affected mode: %d of %d tests. This is not the full check.\n", report.n_run, report.n_total);
    end
    if report.n_total == 0 || report.n_failed > 0 || ~isempty(report.problems)
        error("repo_build_plan:tests", "%s", strjoin([sprintf("%d of %d tests failed or incomplete", ...
            report.n_failed, report.n_run); report.problems], newline));
    end
end

function poolAction(context)
    original = path;
    cleaner = onCleanup(@() path(original));
    results = run(testrunner("textoutput"), testsuite(fullfile(context.Plan.RootFolder, "tools", "dev", "poolTest.m")));
    if isempty(results) || ~all([results.Passed])
        error("repo_build_plan:pool", "poolTest failed");
    end
end

function coverageAction(context)
    original = path;
    cleaner = onCleanup(@() path(original));
    addpath(fullfile(context.Plan.RootFolder, "tools", "dev"));
    model_coverage(context.Plan.RootFolder);
end

function advisorAction(context)
    original = path;
    cleaner = onCleanup(@() path(original));
    addpath(fullfile(context.Plan.RootFolder, "tools", "dev"));
    model_advisor_report(context.Plan.RootFolder);
end
