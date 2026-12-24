classdef projectHomeTest < matlab.unittest.TestCase
    % The generated project home (issue #250, plan section 21): docs/project_home.m is made by tools/build_project_home.m
    % from the help text of the step functions, the schedule and config/. This test keeps the three in step, checks the
    % links, and runs the script the way matlab -batch does. The launcher is tested at the end.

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
        function fileIsCurrent(testCase)
            % The committed page is exactly what the generator writes now: a changed help text or schedule row needs a rebuild.
            built = build_project_home(Write=false);
            testCase.verifyEqual(string(fileread(testCase.Page)), built.text, ...
                "docs/project_home.m is out of date: run build_project_home and commit the result.");
        end

        function tenCoreFunctionsHaveASection(testCase)
            built = build_project_home(Write=false);
            testCase.verifyGreaterThanOrEqual(numel(built.functions), 10);
            for name = reshape(built.functions, 1, [])
                testCase.verifyTrue(contains(built.text, "%[text:anchor:" + replace(name, ".", "_") + "]"), name + " has no section.");
            end
        end

        function everyHomeFunctionIsInTheScript(testCase)
            % A function whose help has a Home: block but is missing from the page (or the reverse) is a sync failure.
            found = string.empty;
            for f = reshape(dir(fullfile(testCase.Root, "src", "**", "*.m")), 1, [])
                lines = readlines(fullfile(f.folder, f.name));
                if any(startsWith(lines, "%   Home:"))
                    found(end+1) = string(f.name); %#ok<AGROW>
                end
            end
            built = build_project_home(Write=false);
            testCase.verifyEqual(sort(found), sort(built.files));
        end

        function everyDocLineHasItsAnchor(testCase)
            built = build_project_home(Write=false);
            for k = 1:numel(built.functions)
                lines = readlines(built.paths(k));
                anchor = "%   Doc: docs/project_home.m#" + replace(built.functions(k), ".", "_");
                testCase.verifyTrue(any(strip(lines, "right") == anchor), built.functions(k) + ": help lacks the line '" + anchor + "'.");
            end
        end

        function linksPointToFiles(testCase)
            built = build_project_home(Write=false);
            targets = regexp(built.text, "\]\((\.\./[^)]+)\)", "tokens");
            testCase.verifyNotEmpty(targets);
            for t = targets
                testCase.verifyTrue(isfile(fullfile(testCase.Root, "docs", t{1}{1})), "Missing link target " + t{1}{1});
            end
        end

        function scheduleTableIsBuiltWhenThePageRuns(testCase)
            % The page holds the call home_schedule(p), no block name: the table follows models.firstFlightSchedule.
            code = codeLines(testCase.Page);
            testCase.verifyTrue(any(code == "home_schedule(p)"), "The page does not call home_schedule(p).");
            table = home_schedule();
            rows = models.firstFlightSchedule();
            testCase.verifyEqual(height(table), numel(rows));
            testCase.verifyEqual(string(table.Block), reshape([rows.block], [], 1));
            inGroup = endsWith(string(table.Page), ["g0" "g1" "g2" "g3"]);
            testCase.verifyFalse(any(isnan(table.Rate_Hz(inGroup))), "A row of a rate group has no rate.");
            testCase.verifyTrue(all(strlength(string(table.Calls(table.Kind == "function"))) > 0), "A function row has no call.");
        end

        function symbolPathsResolve(testCase)
            % Every value of a symbol table comes from config/ when the page runs: each path must exist in p or k.
            [p, k] = home_setup();
            built = build_project_home(Write=false);
            for path = reshape(built.paths_of_symbols, 1, [])
                testCase.verifyTrue(home_has(p, k, path), "The symbol path " + path + " does not exist in p or k.");
            end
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
            prose = regexprep(prose, "\([^)]*\.m\)", "");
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

        function startupIsGuarded(testCase)
            % In the code of startup.m (comments left out) the call sits inside the desktop-and-not-batch test.
            code = join(codeLines(fullfile(testCase.Root, "startup.m")), newline);
            testCase.verifyEqual(count(code, "open_project_home"), 1, "startup.m calls open_project_home exactly once.");
            testCase.verifyTrue(contains(code, regexpPattern("if usejava\(""desktop""\) && ~batchStartupOptionUsed\s+try\s+open_project_home\(""startup""\);")), ...
                "startup.m must call open_project_home(""startup"") only inside if usejava(""desktop"") && ~batchStartupOptionUsed.");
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

        function everyDocLineBelongsToAHomeBlock(testCase)
            for f = reshape(dir(fullfile(testCase.Root, "src", "**", "*.m")), 1, [])
                lines = readlines(fullfile(f.folder, f.name));
                hasDoc = any(startsWith(lines, "%   Doc: docs/project_home.m#"));
                hasHome = any(strip(lines, "right") == "%   Home:");
                testCase.verifyEqual(hasDoc, hasHome, f.name + ": a Doc line and a Home block go together.");
            end
        end

        function valuesAndVariablesAreFormatted(testCase)
            % The two tables of the page: every kind of leaf has a text, and nothing of p or k is left out.
            [p, k] = home_setup();
            s = struct("a", 2.5, "b", [1 2 3], "c", 'quad_x', "d", ["u" "v"], "e", [], "f", ones(5, 6), "g", true, ...
                "h", struct("z", {1, 2}), "i", {{1, 2}});
            at = @(name) home_value(s, [], "p." + name);
            testCase.verifyEqual(at("a"), "2.5");
            testCase.verifyEqual(at("b"), "[1 2 3]");
            testCase.verifyEqual(at("c"), "quad_x");
            testCase.verifyEqual(at("d"), "u, v");
            testCase.verifyEqual(at("e"), "empty");
            testCase.verifyEqual(at("f"), "5x6 double");
            testCase.verifyEqual(at("g"), "1");
            names = string(home_variables(s, "s").Name);
            testCase.verifyTrue(all(ismember(["s.h(1).z" "s.h(2).z" "s.i"], names)), "A struct array or a cell is missing.");
            names = string(home_variables(p, "p").Name);
            for group = ["propulsion" "rotor" "vehicle" "alloc"]
                testCase.verifyTrue(any(startsWith(names, "p." + group)), group + " is missing from the table of p.");
            end
            testCase.verifyTrue(any(startsWith(string(home_variables(k, "k").Name), "k.gains.")), "k.gains is missing from the table of k.");
        end

        function theGeneratorStopsOnABrokenBlock(testCase)
            % A seeded fault of each kind gives its error, so a typo cannot drop a block silently.
            fixture = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            root = string(fixture.Folder);
            mkdir(fullfile(root, "src", "+x")); mkdir(fullfile(root, "src", "+models")); mkdir(fullfile(root, "docs"));
            writelines(["function rows = firstFlightSchedule()"; "rows = struct(""block"", ""b"", ""scope"", ""top/g0"", ""call"", ""x.one(1)"");"; "end"], ...
                fullfile(root, "src", "+models", "firstFlightSchedule.m"));
            good = ["%   Home:"; "%     order | 1"; "%     eq | a = b"; "%   Doc: docs/project_home.m#x_one"];
            write = @(name, block) writelines(["function y = " + name + "(x)"; "%" + upper(name) + " Test function."; block; "y = x;"; "end"], ...
                fullfile(root, "src", "+x", name + ".m"));
            write("one", good);
            testCase.verifyClass(build_project_home(Root=root, Write=false).text, "string");
            write("one", ["%   Home:"; "%    order | 1"; "%     eq | a = b"; "%   Doc: docs/project_home.m#x_one"]);   % 4 spaces
            testCase.verifyError(@() build_project_home(Root=root, Write=false), "build_project_home:format");
            write("one", good(1:3));   % no Doc line
            testCase.verifyError(@() build_project_home(Root=root, Write=false), "build_project_home:format");
            write("one", good);
            write("two", ["%   Home:"; "%     order | 1"; "%     eq | c = d"; "%   Doc: docs/project_home.m#x_two"]);
            testCase.verifyError(@() build_project_home(Root=root, Write=false), "build_project_home:order");
            write("two", ["%   Home:"; "%     order | 2"; "%     via | nothingCallsThis"; "%     eq | c = d"; "%   Doc: docs/project_home.m#x_two"]);
            testCase.verifyError(@() build_project_home(Root=root, Write=false), "build_project_home:via");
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
