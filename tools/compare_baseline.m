function [ok, report] = compare_baseline(signals, baseline)
%COMPARE_BASELINE Compare signals with a stored baseline, one absolute tolerance per signal (issue #99).
%   [ok, report] = compare_baseline(signals, baseline)
%     signals   struct: time_s (Nx1, s) and one NxM matrix per signal
%     baseline  struct with signals (the same fields and sizes) and tolerance (one absolute tolerance per signal, in the unit
%               of the signal), or the .mat file that holds both (tests/baselines/, tools/record_baseline.m)
%   The comparison is Simulink.sdi.compareRuns, one SDI signal per column. ok is true when every column is within its
%   tolerance. report is a table: signal, tolerance, max_difference, pass. The two SDI runs are deleted again.
%   Error id: compare_baseline:signals (fields, sizes or time stamps differ from the baseline).
    if ~isstruct(baseline)
        baseline = load(baseline, "signals", "tolerance");
    end
    expected = baseline.signals;
    names = setdiff(string(fieldnames(expected)), "time_s", "stable");
    if ~isempty(setxor(string(fieldnames(signals)), string(fieldnames(expected)))) ...
            || ~isempty(setxor(string(fieldnames(baseline.tolerance)), names))
        error("compare_baseline:signals", "the signals or the tolerances are not those of the baseline.");
    end
    for name = ["time_s"; names]'
        if ~isequal(size(signals.(name)), size(expected.(name)))
            error("compare_baseline:signals", "%s has another size than in the baseline.", name);
        end
    end
    if ~all(abs(signals.time_s - expected.time_s) <= 1e-9)   % s, far below a sample
        error("compare_baseline:signals", "the time stamps are not those of the baseline.");
    end

    [run1, label] = createRun("baseline", expected, expected.time_s, names);
    closer1 = onCleanup(@() Simulink.sdi.deleteRun(run1));
    run2 = createRun("new", signals, expected.time_s, names);
    closer2 = onCleanup(@() Simulink.sdi.deleteRun(run2));
    baseRun = Simulink.sdi.getRun(run1);
    tolerance = zeros(numel(label), 1);
    for k = 1:numel(label)
        tolerance(k) = baseline.tolerance.(extractBefore(label(k) + "(", "("));
        signal = baseRun.getSignalByIndex(k);
        assert(string(signal.Name) == label(k), "compare_baseline:order", "unexpected SDI signal %s.", signal.Name);
        signal.AbsTol = tolerance(k);
        signal.RelTol = 0;
        signal.TimeTol = 0;
    end
    result = Simulink.sdi.compareRuns(run1, run2);
    difference = NaN(numel(label), 1);
    pass = false(numel(label), 1);   % a signal without a result fails
    for k = 1:result.Count
        r = result.getResultByIndex(k);
        row = label == string(r.Name);
        difference(row) = r.MaxDifference;
        pass(row) = r.Status == Simulink.sdi.ComparisonSignalStatus.WithinTolerance;
    end
    ok = all(pass);
    report = table(label, tolerance, difference, pass, 'VariableNames', {'signal', 'tolerance', 'max_difference', 'pass'});
end

function [id, label] = createRun(runName, signals, time, names)
    % One SDI signal per column, named "signal" or "signal(column)".
    label = strings(0, 1);
    series = {};
    for name = names'
        for c = 1:size(signals.(name), 2)
            label(end + 1, 1) = name; %#ok<AGROW>
            if size(signals.(name), 2) > 1
                label(end) = name + "(" + c + ")";
            end
            series{end + 1} = timeseries(signals.(name)(:, c), time, "Name", char(label(end))); %#ok<AGROW>
        end
    end
    id = Simulink.sdi.createRun(char(runName), "namevalue", cellstr(label'), series);
end
