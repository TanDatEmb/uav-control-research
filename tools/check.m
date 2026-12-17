function check()
%CHECK Local quality gate (this repo has no CI). Run before every PR, from the repo root:
%
%       matlab -batch "addpath('tools'); check"
%
%   (After M0 the MATLAB Project puts tools/ on the path and `matlab -batch "check"` suffices.)
%   Steps: (1) forbidden files, (2) static analysis, (3) ICD, (4) truth separation, (5) tests.
%   Errors out when any step fails, so `matlab -batch` returns a non-zero exit code.
%   Paste the printed output into the PR. Agents without MATLAB must write `check: NOT RUN`.

    root = fileparts(fileparts(mfilename("fullpath")));
    failures = strings(0, 1);

    % 1. Forbidden files tracked by git --------------------------------------------------
    [st, out] = system(sprintf('git -C "%s" ls-files', root));
    if st ~= 0
        failures(end+1) = "git ls-files failed (is this a git repo?)";
    else
        files = splitlines(string(strtrim(out)));
        files = files(files ~= "");
        bad = regexp(files, '(^|/)slprj/|\.slxc$|\.asv$|\.autosave$|\.sldd$|(^|/)results/', 'once');
        bad = ~cellfun(@isempty, bad);
        for f = reshape(files(bad), 1, [])
            failures(end+1) = "forbidden tracked file: " + f; %#ok<AGROW>
        end
        for f = reshape(files, 1, [])
            p = fullfile(root, f);
            if isfile(p)
                info = dir(p);
                if info.bytes > 5e6
                    failures(end+1) = sprintf("file > 5 MB: %s (%.1f MB)", f, info.bytes/1e6); %#ok<AGROW>
                end
            end
        end
    end
    fprintf("[1/5] forbidden files ........ %s\n", status(failures));

    % 2. Static analysis -----------------------------------------------------------------
    before = numel(failures);
    dirs = ["src", "icd", "tools", "tests", "config"];
    dirs = dirs(isfolder(fullfile(root, dirs)));
    for d = dirs
        issues = codeIssues(fullfile(root, d)).Issues;
        if ~isempty(issues)
            errs = issues(issues.Severity == "error", :);
            for r = 1:height(errs)
                failures(end+1) = sprintf("%s: %s", errs.FullFilename(r), ...
                    errs.Description(r)); %#ok<AGROW>
            end
        end
    end
    fprintf("[2/5] static analysis ........ %s\n", status(failures(before+1:end)));

    % 3. ICD builds (icd_buses itself errors on missing units/frame) ---------------------
    before = numel(failures);
    addpath(fullfile(root, "icd"));
    try
        buses = icd_buses();
        names = fieldnames(buses);
        if isempty(names)
            failures(end+1) = "ICD defines no buses";
        end
        for i = 1:numel(names)
            b = buses.(names{i});
            if isempty(b.Elements) || ~contains(string(b.Description), "Ts=")
                failures(end+1) = sprintf("ICD bus %s: no elements or no Ts in description", names{i}); %#ok<AGROW>
            end
        end
    catch ME
        failures(end+1) = "icd_buses failed: " + string(ME.message);
    end
    fprintf("[3/5] ICD ..................... %s\n", status(failures(before+1:end)));

    % 4. Truth separation (text scan; the Advisor reviews .slx wiring) --------------------
    before = numel(failures);
    guarded = ["src/+estimator", "src/+ctrl", "src/+alloc"];
    for g = guarded
        gdir = fullfile(root, g);
        if isfolder(gdir)
            mf = dir(fullfile(gdir, "**", "*.m"));
            for k = 1:numel(mf)
                txt = fileread(fullfile(mf(k).folder, mf(k).name));
                if contains(txt, "VehicleTruth")
                    failures(end+1) = "truth leak: " + string(mf(k).name) + " references VehicleTruth"; %#ok<AGROW>
                end
            end
        end
    end
    fprintf("[4/5] truth separation ....... %s\n", status(failures(before+1:end)));

    % 5. Tests ---------------------------------------------------------------------------
    before = numel(failures);
    testDir = fullfile(root, "tests");
    if isfolder(testDir)
        addpath(genpath(fullfile(root, "src")));
        results = runtests(testDir, "IncludeSubfolders", true);
        nFail = nnz([results.Failed] | [results.Incomplete]);
        if nFail > 0
            failures(end+1) = sprintf("%d of %d tests failed or incomplete", nFail, numel(results));
        end
        fprintf("[5/5] tests .................. %s (%d run)\n", status(failures(before+1:end)), numel(results));
    else
        fprintf("[5/5] tests .................. SKIP (no tests/ folder yet)\n");
    end

    % Summary ----------------------------------------------------------------------------
    if isempty(failures)
        fprintf("CHECK PASSED\n");
    else
        fprintf("CHECK FAILED (%d):\n", numel(failures));
        fprintf("  - %s\n", failures);
        error("check:failed", "Quality gate failed with %d problem(s).", numel(failures));
    end
end

function s = status(f)
    if isempty(f), s = "OK"; else, s = "FAIL"; end
end
