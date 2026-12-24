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

        function scheduleRowsAreAllListed(testCase)
            % The page builds its schedule table from models.firstFlightSchedule when it runs: it holds the call and no names.
            built = build_project_home(Write=false);
            testCase.verifyTrue(contains(built.text, "models.firstFlightSchedule"));
            table = home_schedule();
            rows = models.firstFlightSchedule();
            testCase.verifyEqual(height(table), numel(rows));
            testCase.verifyEqual(string(table.Block), reshape([rows.block], [], 1));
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
            % Owner rule: no parameter value in the text. Test: the formatted value of key config numbers is not in the page.
            [p, k] = home_setup();
            text = string(fileread(testCase.Page));
            values = [p.vehicle.mass_kg, p.contact.damping_n_s_m, p.battery_params.wiring_resistance_ohm, ...
                p.propulsion.advance_ratio_table.diameter_m, p.alloc.THR_MDL_FAC];
            for v = values
                testCase.verifyFalse(contains(text, compose("%.4g", v)), "A config value is typed in the page: " + compose("%.4g", v));
            end
        end

        function scriptRunsInBatch(testCase)
            % Run the page as matlab -batch does: no error, under 60 s, nothing opened.
            figuresBefore = numel(findall(groot, "Type", "figure"));
            t = tic;
            evalc("run(char(testCase.Page))");
            testCase.verifyLessThan(toc(t), 60);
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
            if hadValue, old = getpref(group, "home_at_start"); end
            testCase.addTeardown(@() restore(group, hadValue, hadValue && old));
            open_project_home("off");
            testCase.verifyFalse(open_project_home("status"));
            open_project_home("on");
            testCase.verifyTrue(open_project_home("status"));
        end

        function startupIsGuarded(testCase)
            text = string(fileread(fullfile(testCase.Root, "startup.m")));
            testCase.verifyTrue(contains(text, "usejava(""desktop"")") && contains(text, "batchStartupOptionUsed"), ...
                "startup.m must open the home only on a desktop start.");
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
