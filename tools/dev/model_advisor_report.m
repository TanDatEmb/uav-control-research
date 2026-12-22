function model_advisor_report(root)
%MODEL_ADVISOR_REPORT Developer job: Model Advisor MAB report (issue #100, ADR-0006 D40). Not part of check.
%   Runs every Model Advisor check whose id starts with mathworks.jmaab (the current MAB guidelines; the mathworks.maab
%   ids are retired) on models/uav_first_flight.slx (needs Simulink Check) and
%   writes an HTML report to results/model_advisor/. Findings are listed, never a gate.
    folder = fullfile(root, "results", "model_advisor");
    if ~isfolder(folder), mkdir(folder); end
    name = "uav_first_flight";
    if bdIsLoaded(name)
        error("model_advisor_report:loaded", "%s is open: close it first.", name);
    end
    load_system(fullfile(root, "models", name + ".slx"));
    closer = onCleanup(@() close_system(name, 0));
    ids = string(Simulink.ModelAdvisor.getModelAdvisor(char(name), "new").getCheckAll);
    ids = ids(startsWith(ids, "mathworks.jmaab."));
    if isempty(ids)
        error("model_advisor_report:noChecks", "No MAB checks found: is Simulink Check installed?");
    end
    result = ModelAdvisor.run(char(name), cellstr(ids), "Force", "on", "DisplayResults", "None", ...
        "ReportFormat", "html", "ReportPath", char(folder), "ReportName", "model_advisor");
    fprintf("%d MAB checks: %d passed, %d with warnings, %d failed, %d not run\n", numel(ids), result{1}.numPass, ...
        result{1}.numWarn, result{1}.numFail, result{1}.numNotRun);
    fprintf("Report folder: %s\n", folder);
end
