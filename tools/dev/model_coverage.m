function model_coverage(root)
%MODEL_COVERAGE Developer job: Simulink coverage of the campaign cases (issue #100, ADR-0006 D40). Not part of check.
%   Runs every case with cvsim (needs Simulink Coverage, not Simulink Test) and writes one HTML report over all cases to
%   results/coverage/. Decision, condition and MCDC coverage, including the src/ functions the blocks call.
%   Until tools/run_campaign.m exists (issue #99) the campaign is its one case for the model, the first flight; the
%   other first-flight scenarios start in the air and run through tools/run_loop.m only.
    folder = fullfile(root, "results", "coverage");
    if ~isfolder(folder), mkdir(folder); end
    name = "uav_first_flight";
    if bdIsLoaded(name)
        error("model_coverage:loaded", "%s is open: close it first.", name);
    end
    load_system(fullfile(root, "models", name + ".slx"));
    closer = onCleanup(@() close_system(name, 0));
    cases = struct("name", "first_flight");
    total = [];
    for c = cases
        [p, ic] = models.firstFlightSetup();
        in = Simulink.SimulationInput(name);
        in = in.setVariable("p", p, "Workspace", name);
        in = in.setVariable("ic", ic, "Workspace", name);
        in = in.setModelParameter("StopTime", sprintf("%.17g", p.n_steps * p.dt0), "SignalLogging", "off", ...
            "CovEnable", "on", "CovMetricStructuralLevel", "MCDC", "CovExternalEMLEnable", "on");
        data = cvsim(in);
        if isempty(total), total = data; else, total = total + data; end
        fprintf("case %s done\n", c.name);
    end
    cvhtml(char(fullfile(folder, "coverage")), total, "-sRT=0");
    for metric = ["decision", "condition", "mcdc"]
        value = feval(metric + "info", total, char(name));
        fprintf("%s coverage: %d of %d (%.1f %%)\n", metric, value(1), value(2), 100 * value(1) / value(2));
    end
    fprintf("Report: %s\n", fullfile(folder, "coverage.html"));
end
