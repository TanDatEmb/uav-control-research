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
            addpath(fullfile(testCase.Root, "tools"), fullfile(testCase.Root, "src"), genpath(fullfile(testCase.Root, "config")));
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
