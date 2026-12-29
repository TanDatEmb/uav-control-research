classdef projectHomeTest < matlab.unittest.TestCase
    % The project home (issues #250, #321): docs/project_home.m opens the model and links to the live scripts of docs/live
    % (tests/liveScriptsTest.m). This test checks its links and tables and runs it the way matlab -batch does. The launcher is
    % tested at the end.

    properties
        Root (1,1) string
        Page (1,1) string
    end

    methods (TestClassSetup)
        function paths(testCase)
            testCase.Root = string(fileparts(fileparts(mfilename("fullpath"))));
            testCase.Page = fullfile(testCase.Root, "docs", "project_home.m");
            original = path;
            testCase.addTeardown(@() path(original));
            addpath(fullfile(testCase.Root, "tools"), fullfile(testCase.Root, "src"), genpath(fullfile(testCase.Root, "config")));
        end
    end

    methods (Test)
        function linksPointToFiles(testCase)
            % Issue #369: a relative link goes to the web browser in a plain-text live script; a link to a file of the project is
            % `matlab:open_project_file('<path from the project folder>')`.
            text = fileread(testCase.Page);
            testCase.verifyEmpty(regexp(regexprep(text, "\]\(matlab:open_project_file\('[^']+'\)\)", ""), "\]\((?!https?:|#)[^)]+\)", "match"), "A link that opens the web browser.");
            targets = string(regexp(text, "(?<=open_project_file\(')[^']+(?='\))", "match"));
            testCase.verifyNotEmpty(targets);
            for t = targets
                testCase.verifyTrue(isfile(fullfile(testCase.Root, t)), "Missing link target " + t);
            end
        end

        function gettingStartedLinksAreCanonical(testCase)
            text = fileread(fullfile(testCase.Root, "examples", "getting_started.m"));
            testCase.verifyEmpty(regexp(regexprep(text, "\]\(matlab:open_project_file\('[^']+'\)\)", ""), "\]\((?!https?:|#)[^)]+\)", "match"));
            targets = string(regexp(text, "(?<=open_project_file\(')[^']+(?='\))", "match"));
            testCase.verifyNotEmpty(targets);
            for t = targets
                testCase.verifyTrue(isfile(fullfile(testCase.Root, t)), "Missing link target " + t);
            end
        end

        function openProjectFileIsSafeAndDoesNothingInBatch(testCase)
            % Any current folder, no desktop: nothing opens. A path outside the project or without a file is an error.
            here = cd(tempdir);
            testCase.addTeardown(@() cd(here));
            testCase.verifyError(@() open_project_file("../outside.m"), "uav:openProjectFile:outside");
            testCase.verifyError(@() open_project_file("docs/../../outside.m"), "uav:openProjectFile:outside");
            testCase.verifyError(@() open_project_file("/etc/passwd"), "uav:openProjectFile:outside");
            testCase.verifyError(@() open_project_file("C:\x.m"), "uav:openProjectFile:outside");
            testCase.verifyError(@() open_project_file('docs/live/no_such_chapter.m'), "uav:openProjectFile:missing");
            testCase.assumeTrue(batchStartupOptionUsed() || ~usejava("desktop"), "Needs a session without a desktop.");
            testCase.verifyFalse(open_project_file('docs/live/math_frames.m'));
        end

        function scheduleTableIsBuiltWhenThePageRuns(testCase)
            % The reference page holds the call home_schedule(p), no block name: the table follows models.firstFlightSchedule.
            code = codeLines(fullfile(testCase.Root, "docs", "live", "reference.m"));
            testCase.verifyTrue(any(code == "home_schedule(p)"), "The reference page does not call home_schedule(p).");
            table = home_schedule();
            rows = models.firstFlightSchedule();
            testCase.verifyEqual(height(table), numel(rows));
            testCase.verifyEqual(string(table.Block), reshape([rows.block], [], 1));
            testCase.verifyEqual(string(table.Page(table.Block == "mc_rate_control")), "flight_stack/rate_loop");
            testCase.verifyFalse(any(ismissing(table.Rate) | string(table.Rate) == ""), "A row has no rate.");
            testCase.verifyTrue(all(string(table.Calls) ~= ""), "A row has no call.");
            testCase.verifyFalse(any(contains(string(table.Rate), "NaN")));
        end

        function pageHoldsNoParameterValue(testCase)
            % Owner rule: no parameter value in the text. Every number of the prose (equations, code and test points left
            % out) must differ from every numeric value of p and k. Whole numbers up to 10 are left out: a count in a
            % sentence cannot be told from a parameter equal to it.
            [p, k] = home_setup();
            values = unique(round([leaves(p), leaves(k)], 6));
            values = values(isfinite(values) & values ~= 0 & ~(values == round(values) & abs(values) <= 10));
            prose = string(readlines(testCase.Page));
            prose = prose(startsWith(prose, "%[text]"));
            prose = regexprep(prose, "(?<=\])\(matlab:open_project_file\('[^']+'\)\)", "");
            numbers = str2double(string(regexp(join(prose, " "), "(?<![\w.])-?\d+(\.\d+)?([eE][+-]?\d+)?(?![\d.])", "match")));
            typed = intersect(round(numbers, 6), values);
            testCase.verifyEmpty(typed, "A value of config/ is typed in the prose: " + join(string(typed), ", "));
        end

        function scriptRunsInBatch(testCase)
            % Run the page as matlab -batch does: no error, under 60 s, nothing opened.
            testCase.assumeTrue(batchStartupOptionUsed() || ~usejava("desktop"), "Needs a session without a desktop.");
            figuresBefore = numel(findall(groot, "Type", "figure"));
            t = tic;
            loaded = bdIsLoaded("uav_first_flight");
            evalc("run(char(testCase.Page))");
            testCase.verifyLessThan(toc(t), 60);
            testCase.verifyEqual(bdIsLoaded("uav_first_flight"), loaded, "Running the page loaded the model.");
            testCase.verifyEqual(numel(findall(groot, "Type", "figure")), figuresBefore);
        end

        function buttonStaysAWordInBatch(testCase)
            % The button section opens the model only in the desktop: under -batch it does nothing.
            testCase.assumeTrue(batchStartupOptionUsed() || ~usejava("desktop"), "Needs a session without a desktop.");
            loaded = bdIsLoaded("uav_first_flight");   % another test may have loaded it: only a change counts
            testCase.verifyFalse(open_project_home("startup"));
            testCase.verifyFalse(open_project_home());
            testCase.verifyEqual(bdIsLoaded("uav_first_flight"), loaded, "open_project_home loaded the model without a desktop.");
        end
    end

    methods (Test)
        function everyLiveScriptIsLinked(testCase)
            text = fileread(testCase.Page);
            for f = reshape(dir(fullfile(testCase.Root, "docs", "live", "*.m")), 1, [])
                testCase.verifyTrue(contains(text, "(matlab:open_project_file('docs/live/" + f.name + "'))"), "The page does not link to " + f.name);
            end
        end

        function theLevelTableFollowsTheSets(testCase)
            levels = home_levels();
            testCase.verifyEqual(string(levels.x500_L1(levels.Part == "motor")), "dcMotor");
            testCase.verifyEqual(height(levels), numel(fieldnames(variant_sets().x500_L0)));
        end

        function switchIsStoredInAPreference(testCase)
            group = "uav_control_research";
            hadValue = ispref(group, "home_at_start");
            old = hadValue && getpref(group, "home_at_start");
            testCase.addTeardown(@() restore(group, hadValue, old));
            open_project_home("off");
            testCase.verifyFalse(open_project_home("status"));
            open_project_home("on");
            testCase.verifyTrue(open_project_home("status"));
        end

        function startupOpensThePageOnceAndSafely(testCase)
            % The startup file of the project makes the one call, inside try; startup.m opens the project and makes none.
            code = join(codeLines(fullfile(testCase.Root, "tools", "shortcuts", "home_at_project_start.m")), newline);
            testCase.verifyTrue(startsWith(code, "try" + newline + "open_project_home(""startup"");" + newline + "catch"));
            testCase.verifyEqual(count(code, "open_project_home"), 1);
            code = join(codeLines(fullfile(testCase.Root, "startup.m")), newline);
            testCase.verifyEqual(count(code, "open_project_home"), 0);
        end

        function theDecisionTable(testCase)
            % action, desktop, batch, switch -> open
            cases = {"open", true, false, false, true; "open", false, false, true, false; "open", true, true, true, false; ...
                "model", true, false, false, true; "model", false, false, true, false; ...
                "startup", true, false, true, true; "startup", true, false, false, false; "startup", false, false, true, false; ...
                "startup", true, true, true, false};
            for c = cases'
                testCase.verifyEqual(home_should_open(c{1}, c{2}, c{3}, c{4}), c{5}, sprintf("%s desktop %d batch %d switch %d", c{1:4}));
            end
        end

        function theShortcutScriptsRun(testCase)
            % The shortcuts run as scripts from the toolbar (the project runs them from their own folder): without a
            % desktop the first opens nothing, the second flips the switch and is run twice to put it back.
            testCase.assumeTrue(batchStartupOptionUsed() || ~usejava("desktop"), "Needs a session without a desktop.");
            group = "uav_control_research";
            hadValue = ispref(group, "home_at_start");
            old = hadValue && getpref(group, "home_at_start");
            testCase.addTeardown(@() restore(group, hadValue, old));
            setpref(group, "home_at_start", true);
            folder = fullfile(testCase.Root, "tools", "shortcuts");
            evalc("run(fullfile(folder, ""show_project_home.m""))");
            evalc("run(fullfile(folder, ""toggle_home_at_start.m""))");
            testCase.verifyFalse(open_project_home("status"));
            evalc("run(fullfile(folder, ""toggle_home_at_start.m""))");
            testCase.verifyTrue(open_project_home("status"));
        end

        function valuesAndVariablesAreFormatted(testCase)
            % The two tables of the page: every kind of leaf has a text, and nothing of p or k is left out.
            [p, k] = home_setup();
            s = struct("a", 2.5, "b", [1 2 3], "c", 'quad_x', "d", ["u" "v"], "e", [], "f", ones(5, 6), "g", true, ...
                "h", struct("z", {1, 2}), "i", {{1, 2}}, "j", propulsion.MotorModel.dcMotor);
            at = @(name) home_value(s, [], "p." + name);
            testCase.verifyEqual(at("a"), "2.5");
            testCase.verifyEqual(at("b"), "[1 2 3]");
            testCase.verifyEqual(at("c"), "quad_x");
            testCase.verifyEqual(at("d"), "u, v");
            testCase.verifyEqual(at("e"), "empty");
            testCase.verifyEqual(at("f"), "5x6 double");
            testCase.verifyEqual(at("g"), "1");
            testCase.verifyEqual(at("j"), "dcMotor");   % the name of the level, not its number
            testCase.verifyEqual(at("h(2).z"), "2");
            names = string(home_variables(s, "s").Name);
            testCase.verifyTrue(all(ismember(["s.h(1).z" "s.h(2).z" "s.i"], names)), "A struct array or a cell is missing.");
            names = string(home_variables(p, "p").Name);
            for group = ["propulsion" "rotor" "vehicle" "alloc"]
                testCase.verifyTrue(any(startsWith(names, "p." + group)), group + " is missing from the table of p.");
            end
            testCase.verifyTrue(any(startsWith(string(home_variables(k, "k").Name), "k.gains.")), "k.gains is missing from the table of k.");
        end

    end
end

function restore(group, hadValue, value)
    if hadValue
        setpref(group, "home_at_start", value);
    elseif ispref(group, "home_at_start")
        rmpref(group, "home_at_start");
    end
end

function lines = codeLines(file)
    % Lines of a file that are not comments, trimmed.
    lines = strip(readlines(file));
    lines = lines(lines ~= "" & ~startsWith(lines, "%"));
end

function values = leaves(s)
    % Every numeric value inside a struct (struct arrays and nested structs included).
    values = [];
    for field = reshape(string(fieldnames(s)), 1, [])
        for item = reshape(s.(field), 1, [])
            if isstruct(item)
                values = [values, leaves(item)]; %#ok<AGROW>
            elseif (isnumeric(item) || islogical(item)) && ~isenum(item)
                values = [values, double(item(:)')]; %#ok<AGROW>
            end
        end
    end
end
