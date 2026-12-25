function [tests, problems] = merge_test_results(names, files, parts)
%MERGE_TEST_RESULTS One table from the results of several runs, with a check that no selected test is missing (issue #100).
%   [tests, problems] = merge_test_results(names, files, parts)
%     names, files  string columns: every selected test and its test file
%     parts         cell array, one element per run: a table (name, failed, duration_s, optional skipped), or a string that says why the
%                   run gave no result (a lost worker)
%     tests         table: name, file, failed, duration_s, skipped ("" where a part has no such column)
%     problems      string column: the strings in parts, and a line when a selected test has no result or more than one
    lost = cellfun(@isstring, parts);
    problems = reshape(string(parts(lost)), [], 1);
    empty = table(strings(0, 1), false(0, 1), zeros(0, 1), strings(0, 1), ...
        'VariableNames', {'name', 'failed', 'duration_s', 'skipped'});
    tables = parts(~lost);
    for k = 1:numel(tables)
        if ~ismember('skipped', tables{k}.Properties.VariableNames)
            tables{k}.skipped = strings(height(tables{k}), 1);
        end
    end
    tests = vertcat(empty, tables{:});
    if ~isequal(sort(tests.name), sort(names))
        problems(end + 1, 1) = sprintf("%d of %d selected tests gave a result", height(tests), numel(names));
    end
    [~, row] = ismember(tests.name, names);
    tests = tests(row > 0, :);
    tests = addvars(tests, files(row(row > 0)), 'After', 'name', 'NewVariableNames', 'file');
end
