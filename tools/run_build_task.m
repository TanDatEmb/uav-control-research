function [failure, upToDate] = run_build_task(root, name, args)
%RUN_BUILD_TASK Run one task of tools/repo_build_plan.m and report the outcome instead of raising it (issue #100).
%   [failure, upToDate] = run_build_task(root, name, args) returns failure "" when the task passed or was skipped
%   because nothing changed (then upToDate is true), else the error message of the task. args is a cell row of task
%   arguments (default {}). Only this task runs: the tasks model and test need the dictionary, which check builds first.
%   While another project is open buildtool refuses the task, which then counts as a failure.
    if nargin < 3
        args = {};
    end
    upToDate = false;
    try
        [text, result] = evalc('run(repo_build_plan(buildplan({}, "RootFolder", root)), name, {args}, "Skip", setdiff("dictionary", name))');
    catch err
        failure = name + " task failed: " + string(err.message);
        return
    end
    task = result.TaskResults([result.TaskResults.Name] == name);
    failure = "";
    if result.Failed
        failure = name + " task failed:" + newline + strip(string(text));
    else
        upToDate = task.UpToDate;
    end
end
