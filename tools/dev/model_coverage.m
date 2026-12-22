function model_coverage(root, stopTime)
%MODEL_COVERAGE Developer job: Simulink coverage of the campaign cases (issue #100, ADR-0006 D40). Not part of check.
%   Runs every case with cvsim (needs Simulink Coverage, not Simulink Test) and writes one HTML report over all cases to
%   results/coverage/. Decision, condition and MCDC coverage, including the src/ functions the blocks call.
%   Until tools/run_campaign.m exists (issue #99) the campaign is its one case for the model, the first flight; the
%   other first-flight scenarios start in the air and run through tools/run_loop.m only.
%   model_coverage(root, stopTime) stops the run earlier (text, in s).
    if nargin < 2
        stopTime = "p.n_steps * p.dt0";
    end
    folder = fullfile(root, "results", "coverage");
    if ~isfolder(folder), mkdir(folder); end
    name = "uav_first_flight";
    if bdIsLoaded(name)
        error("model_coverage:loaded", "%s is open: close it first.", name);
    end
    load_system(fullfile(root, "models", name + ".slx"));
    closer = onCleanup(@() close_system(name, 0));
    % The model workspace holds the first-flight case when the model loads (models.firstFlightSetup).
    set_param(name, "SignalLogging", "off", "CovExternalEMLEnable", "on");   % closed without saving
    test = cvtest(char(name));
    test.settings.decision = 1;
    test.settings.condition = 1;
    test.settings.mcdc = 1;
    total = cvsim(test, "StopTime", stopTime);
    cvhtml(char(fullfile(folder, "coverage")), total, "-sRT=0");
    for metric = ["decision", "condition", "mcdc"]
        value = feval(metric + "info", total, char(name));
        if isempty(value) || value(2) == 0
            fprintf("%s coverage of the model blocks: nothing to cover\n", metric);
            continue
        end
        fprintf("%s coverage of the model blocks: %d of %d (%.1f %%)\n", metric, value(1), value(2), 100 * value(1) / value(2));
    end
    fprintf("Report, with one page per src/ function: %s\n", fullfile(folder, "coverage.html"));
end
