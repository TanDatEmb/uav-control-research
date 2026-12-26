classdef liveScriptsTest < matlab.unittest.TestCase
    % The live scripts of docs/live (issue #321) show the mathematics of the model next to the code. The code on a page is
    % a copy of lines of src/, so these tests fail when the source moves on, when a block of the schedule has no section,
    % when a parameter value is typed, or when a page does not run.

    properties (TestParameter)
        page = liveScriptsTest.pages()
    end

    properties
        Root (1,1) string
    end

    methods (TestClassSetup)
        function paths(testCase)
            testCase.Root = liveScriptsTest.root();
            original = path;
            testCase.addTeardown(@() path(original));
            addpath(fullfile(testCase.Root, "docs", "live", "experiments"), fullfile(testCase.Root, "tools"), fullfile(testCase.Root, "src"), genpath(fullfile(testCase.Root, "config")));
        end
    end

    methods (Test)
        function shownCodeIsInTheSource(testCase, page)
            % A code block names its file in the first line. "% ..." marks left-out lines; the parts between them must
            % stand in the file in this order, line by line. Indentation and empty lines do not count.
            [files, blocks] = codeBlocks(testCase.lines(page));
            for b = 1:numel(files)
                file = fullfile(testCase.Root, files(b));
                testCase.assertTrue(isfile(file), page + " names the missing file " + files(b));
                missing = notInOrder(blocks{b}, contentLines(readlines(file)));
                testCase.verifyEmpty(missing, page + ": not in " + files(b) + " any more: " + join(missing, " / "));
            end
        end

        function theCheckOfTheCodeSeesAChange(testCase)
            source = ["a = 1;" "b = 2;" "c = 3;"];
            testCase.verifyEmpty(notInOrder(["a = 1;" "% ..." "c = 3;"], source));
            testCase.verifyNotEmpty(notInOrder(["a = 1;" "c = 3;"], source));        % a line left out without a mark
            testCase.verifyNotEmpty(notInOrder(["c = 3;" "% ..." "a = 1;"], source));   % wrong order
            testCase.verifyNotEmpty(notInOrder("b = 2.5;", source));
        end

        function everyBlockOfTheScheduleHasASection(testCase)
            rows = models.firstFlightSchedule();
            rows = rows([rows.kind] == "function");
            blocks = models.pagePath([rows.scope] + "/" + [rows.block]);
            named = string.empty;
            for page = liveScriptsTest.pages()
                text = join(testCase.lines(page{1}), newline);
                named = [named, string(regexp(text, "(?<=`)[\w/]+/[\w/]+(?=`)", "match"))]; %#ok<AGROW>
            end
            noEquation = "vehicle/physics/rotor_group/telemetry";   % packs signals of the other rotor blocks into one bus
            testCase.verifyEmpty(setdiff(blocks, [named, noEquation]), "Blocks without a section.");
            testCase.verifyEmpty(setdiff(named, blocks), "A page names a block that the model does not have.");
        end

        function docLinesPointToASection(testCase)
            % The help of a function names its section: "Doc: docs/live/<page>.m#<anchor>".
            found = 0;
            for f = reshape(dir(fullfile(testCase.Root, "src", "**", "*.m")), 1, [])
                target = regexp(fileread(fullfile(f.folder, f.name)), "%   Doc: (docs/\S+)#(\w+)", "tokens", "once");
                if ~isempty(target)
                    found = found + 1;
                    file = fullfile(testCase.Root, target{1});
                    testCase.assertTrue(isfile(file), f.name + ": missing " + target{1});
                    testCase.verifyTrue(contains(fileread(file), "[text:anchor:" + target{2} + "]"), f.name + ": no section " + target{2});
                end
            end
            testCase.verifyGreaterThan(found, 0);
        end

        function linksPointToFiles(testCase, page)
            targets = regexp(join(testCase.lines(page), newline), "(?<=\]\()\.\./[^)]+(?=\))", "match");
            for target = string(targets)
                testCase.verifyTrue(isfile(fullfile(testCase.Root, "docs", "live", target)), page + ": missing " + target);
            end
        end

        function pageHoldsNoParameterValue(testCase, page)
            % Every number in the text and the equations differs from every value of p and k. The copied code is left out
            % (the first test ties it to src/), and so are whole numbers up to 10.
            [p, k] = home_setup();
            values = unique(round([leaves(p), leaves(k)], 6));
            values = values(isfinite(values) & values ~= 0 & ~(values == round(values) & abs(values) <= 10));
            [~, ~, prose] = codeBlocks(testCase.lines(page));
            prose = regexprep(prose(startsWith(prose, "%[text]")), "\([^)]*\.m\)", "");
            numbers = str2double(string(regexp(join(prose, " "), "(?<![\w.])-?\d+(\.\d+)?([eE][+-]?\d+)?(?![\d.])", "match")));
            typed = intersect(round(numbers, 6), values);
            testCase.verifyEmpty(typed, page + ": a value of config/ is typed: " + join(string(typed), ", "));
        end

        function theMotorChapterHoldsForOtherMotors(testCase)
            % Theory and model agree for motors, propellers and batteries far from the configured one, also where the gains are
            % zero (a motor faster than wanted) and where the voltage and not the command limits the speed.
            visible = get(groot, "defaultFigureVisible");
            testCase.addTeardown(@() set(groot, "defaultFigureVisible", visible));
            set(groot, "defaultFigureVisible", "off");
            before = findall(groot, "Type", "figure");
            testCase.addTeardown(@() close(setdiff(findall(groot, "Type", "figure"), before)));
            p = home_setup();
            large = {"speedConstant", 400, "resistance", 0.067, "noLoadCurrent", 1.3, "currentLimit", 30, "inertia", 2.5e-4, ...
                "voltage", 22.2, "mass", 4, "thrustCoefficient", 3.2e-5, "torquePerThrust", 0.019};
            motors = {p, motor_variant(p, inertia=1.1e-4), motor_variant(p, resistance=0.04), motor_variant(p, voltage=11.1), ...
                motor_variant(p, speedConstant=1750, resistance=0.05, noLoadCurrent=1.2, currentLimit=40, inertia=1e-5, voltage=22.2, ...
                mass=0.7, thrustCoefficient=1.6e-6, torquePerThrust=0.0125, commandLimit=3000), ...
                motor_variant(p, large{:}, commandLimit=700), motor_variant(p, large{:}, commandLimit=1000, timeConstant=0.05)};
            for n = 1:numel(motors)
                q = motors{n};
                steady = motor_steady_state(q);
                testCase.verifyEqual(steady.duty, steady.duty_theory, "RelTol", 0.01, "Duty of motor " + n);
                testCase.verifyLessThanOrEqual(max(steady.duty_theory), 1 + 1e-9);
                small = motor_small_step(q, 0.01);
                testCase.verifyEqual(small.dc, small.theory, "AbsTol", 0.01 * 0.01 * hover_speed(q), "Small step of motor " + n);
                large_ = motor_large_step(q);
                testCase.verifyLessThanOrEqual(max(diff(large_.dc)) / q.dt0, large_.slope * (1 + 1e-6), "Acceleration of motor " + n);
                testCase.verifyLessThanOrEqual(max(large_.current), q.propulsion.motor.esc_current_max_a * (1 + 1e-9));
            end
            testCase.verifyEqual(motors{3}.propulsion.motor.governor_kp, 0);   % the case without gains is among them
            testCase.verifyLessThan(motor_top_speed(motors{4}), p.propulsion.SIM_GZ_EC_MAX);   % and the one limited by the voltage
            same = motor_variant(p);
            testCase.verifyEqual(same.propulsion.motor, p.propulsion.motor, "RelTol", 1e-12);
        end

        function pageRuns(testCase, page)
            % Each page runs on its own from its first line and leaves no figure window behind.
            before = findall(groot, "Type", "figure");
            visible = get(groot, "defaultFigureVisible");
            testCase.addTeardown(@() set(groot, "defaultFigureVisible", visible));
            set(groot, "defaultFigureVisible", "off");
            testCase.addTeardown(@() close(setdiff(findall(groot, "Type", "figure"), before)));
            evalc("runPage(fullfile(testCase.Root, ""docs"", ""live"", page + "".m""))");
        end
    end

    methods
        function text = lines(testCase, page)
            text = readlines(fullfile(testCase.Root, "docs", "live", page + ".m"));
        end
    end

    methods (Static)
        function folder = root()
            folder = string(fileparts(fileparts(mfilename("fullpath"))));
        end

        function names = pages()
            files = dir(fullfile(liveScriptsTest.root(), "docs", "live", "*.m"));
            names = cellstr(erase(string({files.name}), ".m"));
        end
    end
end

function runPage(file)
    run(char(file));
end

function [files, blocks, others] = codeBlocks(lines)
    % Code blocks of a page: the file named in the first line and the lines shown. others: the lines outside the blocks.
    files = string.empty;
    blocks = {};
    inside = false(size(lines));
    first = 0;
    for n = 1:numel(lines)
        if startsWith(lines(n), "%[text] ```matlabCodeExample")
            first = n;
        elseif first > 0 && strip(lines(n)) == "%[text] ```"
            shown = replace(extractAfter(lines(first + 1:n - 1), 8), "\\", "\");
            files(end + 1) = strip(extractAfter(shown(1), 1)); %#ok<AGROW>
            blocks{end + 1} = contentLines(shown(2:end)); %#ok<AGROW>
            inside(first:n) = true;
            first = 0;
        end
    end
    others = lines(~inside);
end

function lines = contentLines(lines)
    lines = reshape(strip(lines), 1, []);
    lines = lines(lines ~= "");
end

function missing = notInOrder(shown, source)
    % The first part of the shown lines that does not stand in the source after the part before it; empty when all do.
    missing = string.empty;
    from = 1;
    marks = [0, find(shown == "% ..."), numel(shown) + 1];
    for m = 1:numel(marks) - 1
        part = shown(marks(m) + 1:marks(m + 1) - 1);
        start = 0;
        for n = from:numel(source) - numel(part) + 1
            if isequal(source(n:n + numel(part) - 1), part)
                start = n;
                break
            end
        end
        if start == 0
            missing = part;
            return
        end
        from = start + numel(part);
    end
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
