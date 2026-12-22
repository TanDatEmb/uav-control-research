function [report, text] = trace_report(csv, testFolder)
%TRACE_REPORT Requirement trace: which tests carry the ID of each requirement as a TestTag (issue #99, ADR-0006 D62).
%   trace_report() prints one line per requirement of docs/requirements.csv with its tests in tests/. A requirement without
%   a test shows "NOT TESTED"; a tag of the same form (letters, dash, digits) that is not in the csv shows "NOT IN THE CSV".
%   [report, text] = trace_report(csv, testFolder) reads other files and returns instead of printing. report is a table:
%   id, text, tests (names, comma separated), tested (logical), known (logical, the ID is in the csv).
%   A trace shows that a test exists, not that it passes: check runs the tests.
%   Error id: trace_report:id (an ID twice in the csv).
    root = fileparts(fileparts(mfilename("fullpath")));
    if nargin < 1
        csv = fullfile(root, "docs", "requirements.csv");
    end
    if nargin < 2
        testFolder = fullfile(root, "tests");
    end
    requirements = readtable(csv, "TextType", "string", "Delimiter", ",");
    if numel(unique(requirements.id)) ~= height(requirements)
        error("trace_report:id", "an ID is used twice in %s.", csv);
    end
    suite = matlab.unittest.TestSuite.fromFolder(testFolder, "IncludingSubfolders", true);
    id = strings(0, 1);     % one entry per tag of a test
    name = strings(0, 1);
    for t = reshape(suite, 1, [])
        for tag = reshape(string(t.Tags), 1, [])
            if ~isempty(regexp(tag, "^[A-Z]+-\d+$", "once"))
                id(end + 1, 1) = tag; %#ok<AGROW>
                name(end + 1, 1) = string(t.Name); %#ok<AGROW>
            end
        end
    end
    unknown = setdiff(id, requirements.id);
    ids = [requirements.id; reshape(unknown, [], 1)];
    known = [true(height(requirements), 1); false(numel(unknown), 1)];
    texts = [requirements.text; repmat("", numel(unknown), 1)];
    tests = strings(numel(ids), 1);
    for k = 1:numel(ids)
        tests(k) = join(["", name(id == ids(k))'], ", ");
    end
    tests = extractAfter(tests + "  ", 2);   % drop the leading separator
    tests = strip(tests);
    tested = tests ~= "";
    report = table(ids, texts, tests, tested, known, 'VariableNames', {'id', 'text', 'tests', 'tested', 'known'});

    lines = strings(numel(ids), 1);
    for k = 1:numel(ids)
        if ~known(k)
            lines(k) = ids(k) + "  NOT IN THE CSV: " + tests(k);
        elseif ~tested(k)
            lines(k) = ids(k) + "  NOT TESTED: " + texts(k);
        else
            lines(k) = ids(k) + "  " + texts(k) + ": " + tests(k);
        end
    end
    text = join([lines; sprintf("%d requirements, %d without a test", nnz(known), nnz(known & ~tested))], newline);
    if nargout == 0
        fprintf("%s\n", text);
        clear report
    end
end
