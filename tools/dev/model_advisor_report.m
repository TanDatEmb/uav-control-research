function summary = model_advisor_report(root, options)
%MODEL_ADVISOR_REPORT Developer job: Model Advisor MAB report of the model, saved for a .slx PR (#100, #242, ADR-0008 D5).
%   Not part of check, never a gate (ADR-0006 D39, D40; AGENTS rule 12): needs Simulink Check.
%   model_advisor_report(root) runs every check whose id starts with mathworks.jmaab (the current MAB guidelines; the
%   mathworks.maab ids are retired) on models/uav_first_flight.slx and writes to results/model_advisor/ (git-ignored):
%     model_advisor_<sha>.html   the report, <sha> the short head of the repo (or "nogit")
%     model_advisor_<sha>.csv    one row per check: id, title, status
%   summary = model_advisor_report(...) returns that table. The printed counts go into the PR next to the lint counts.
%   Options: Model (default "uav_first_flight"), Folder (default results/model_advisor of root).
%   A check that cannot run is listed as it is, never counted as passed; a model with a non-empty InitFcn, for
%   example, stops jc_0794.
    arguments
        root (1,1) string = string(fileparts(fileparts(fileparts(mfilename("fullpath")))))
        options.Model (1,1) string = "uav_first_flight"
        options.Folder (1,1) string = ""
    end
    folder = options.Folder;
    if folder == "", folder = fullfile(root, "results", "model_advisor"); end
    if ~isfolder(folder), mkdir(folder); end
    name = options.Model;
    if bdIsLoaded(name)
        error("model_advisor_report:loaded", "%s is open: close it first.", name);
    end
    [st, out] = system(sprintf('git -C "%s" rev-parse --short HEAD', root));
    sha = "nogit";
    if st == 0, sha = strtrim(string(out)); end
    load_system(fullfile(root, "models", name + ".slx"));
    closer = onCleanup(@() close_system(name, 0));
    ids = string(Simulink.ModelAdvisor.getModelAdvisor(char(name), "new").getCheckAll);
    ids = ids(startsWith(ids, "mathworks.jmaab."));
    if isempty(ids)
        error("model_advisor_report:noChecks", "No MAB checks found: is Simulink Check installed?");
    end
    base = "model_advisor_" + sha;
    result = ModelAdvisor.run(char(name), cellstr(ids), "Force", "on", "DisplayResults", "None", ...
        "ReportFormat", "html", "ReportPath", char(folder), "ReportName", char(base));
    r = result{1};
    fprintf("%d MAB checks on %s at %s: %d passed, %d with warnings, %d failed, %d not run\n", numel(ids), name, sha, ...
        r.numPass, r.numWarn, r.numFail, r.numNotRun);
    objs = r.CheckResultObjs;
    checkIds = strings(numel(objs), 1); title = checkIds; status = checkIds;
    for k = 1:numel(objs)
        o = objs(k);
        checkIds(k) = string(o.CheckID); title(k) = string(o.CheckName); status(k) = string(o.Status);
    end
    summary = table(checkIds, title, status, VariableNames=["id", "title", "status"]);
    writetable(summary, fullfile(folder, base + ".csv"));
    fprintf("Report: %s\n", fullfile(folder, base + ".html"));
end
