function plan = repo_build_plan(plan)
%REPO_BUILD_PLAN Add the build tasks of the repo to an empty buildplan at its root, used by buildfile.m and by check (issue #100, ADR-0006 D40, D67).
%   dictionary  model_data.sldd from icd/ and config/ (tools/build_dictionary.m). Skipped when nothing changed.
%               Project startup writes the file anew, so the first run after opening the project builds it once more.
%   model       models/uav_first_flight.slx against its build script. Skipped when the script, the ICD, config/, the .slx,
%               +models (the schedule), the variant tools, the Dashboard panel and the level enumerations are unchanged; a
%               change elsewhere in src/ does not rebuild the model, which only calls those functions.
%               The committed file is replaced only when the canonical dumps differ (tools/model_dump.m).
%               check runs it with Write=false: the gate reports an outdated model and never writes a tracked file.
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
    plan("model") = matlab.buildtool.Task( ...
        "Description", "Rebuild models/uav_first_flight.slx if it no longer matches its build script", ...
        "Dependencies", "dictionary", ...
        "Actions", @modelAction, ...
        "Inputs", ["icd/**/*.m", "config/**/*.m", "src/+models/**/*.m", "src/**/*Model.m", "tools/variant_*.m", ...
        "tools/build_first_flight_model.m", "tools/dashboard_panel.m", "tools/model_dump.m"], ...
        "Outputs", "models/uav_first_flight.slx");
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
    plan.DefaultTasks = ["dictionary", "model"];
end

function dictionaryAction(context)
    lastwarn("");
    build_dictionary(context.Plan.RootFolder);
    if string(lastwarn) ~= ""
        error("repo_build_plan:dictionaryWarned", "build_dictionary warned: %s", lastwarn);
    end
end

function modelAction(context, options)
    arguments
        context
        options.Write (1,1) logical = true
    end
    file = fullfile(context.Plan.RootFolder, "models", "uav_first_flight.slx");
    if bdIsLoaded("uav_first_flight") && get_param("uav_first_flight", "Dirty") == "on"
        error("repo_build_plan:modelOpen", "uav_first_flight is open with unsaved changes: close it first.");
    end
    folder = string(tempname);
    mkdir(folder);
    cleaner = onCleanup(@() rmdir(folder, "s"));
    built = build_first_flight_model(folder);
    if isfile(file) && isequal(dumpFile(file), dumpFile(built))
        return
    end
    if ~options.Write
        error("repo_build_plan:modelOutdated", ...
            "models/uav_first_flight.slx does not match tools/build_first_flight_model.m: run ""buildtool model"" and commit it");
    end
    copyfile(built, file);
    fprintf("Rebuilt %s\n", file);
end

function lines = dumpFile(file)
    [~, name] = fileparts(file);
    load_system(file);
    closer = onCleanup(@() close_system(name, 0));
    lines = model_dump(name);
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
