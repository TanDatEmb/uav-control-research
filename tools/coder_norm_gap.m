function gap = coder_norm_gap()
%CODER_NORM_GAP Reproduce the model/run_loop command gap of issue #56 with the norm of MATLAB Coder (diagnostic).
%   gap = coder_norm_gap() runs tools/run_loop.m on the first-flight cfg of tests/runLoopGoldenTest.m twice: as it is,
%   and with every vecNorm() of ctrl.positionControl (sqrt(sum(v .* v)) since #94) replaced by the scaled sum of squares
%   that MATLAB Coder generates (the compiled MATLAB Function blocks of models/uav_first_flight.slx used it before #94; it
%   can differ by 1 ulp, first at the norm of bodyZ at 15.000 s). Copies of positionControl and its step function go to a
%   temporary folder and into the schedule row; nothing
%   in the repo changes. Not part of check (two 45 s runs).
%   gap fields (rad/s, max abs applied motor command difference): before (until the first touchdown after takeoff),
%   after, first_over_1e9_s (time of the first difference over 1e-9 rad/s, NaN if none).
%   Measured 2026-12-22 before #94, MATLAB R2025b glnxa64 (Intel Core i7-12700H): before 2.25e-8, after 2.87e-4, first 27.79 s,
%   the same as the model (tests/modelEquivalenceTest.m).
    root = fileparts(fileparts(mfilename("fullpath")));
    folder = tempname;
    mkdir(folder);
    previous = path;
    cleanup = onCleanup(@() teardown(previous, folder));   % path first, then the folder

    pos = fileread(fullfile(root, "src", "+ctrl", "positionControl.m"));
    pos = replaceOnce(pos, "= positionControl(", "= positionControlCoderNorm(");
    pos = regexprep(pos, "(?<![\w.])vecNorm\(", "coderNorm(");
    if count(pos, "coderNorm(") < 1
        error("coder_norm_gap:source", "no vecNorm() found in ctrl.positionControl.");
    end
    writeFile(fullfile(folder, "positionControlCoderNorm.m"), pos);
    copyfile(fullfile(root, "src", "+ctrl", "private"), fullfile(folder, "private"));
    writeFile(fullfile(folder, "coderNorm.m"), strjoin([ ...
        "function y = coderNorm(x)"
        "% 2-norm of a double vector as MATLAB Coder generates it (scaled sum of squares)."
        "y = 0;"
        "scale = 3.3121686421112381E-170;"
        "for k = 1:numel(x)"
        "    absxk = abs(x(k));"
        "    if absxk > scale"
        "        t = scale / absxk;"
        "        y = 1 + y * t * t;"
        "        scale = absxk;"
        "    else"
        "        t = absxk / scale;"
        "        y = y + t * t;"
        "    end"
        "end"
        "y = scale * sqrt(y);"
        "end"], newline));
    step = fileread(fullfile(root, "src", "+models", "positionControlStep.m"));
    step = replaceOnce(step, "= positionControlStep(", "= positionStepCoderNorm(");
    step = replaceOnce(step, "= ctrl.positionControl(", "= positionControlCoderNorm(");
    writeFile(fullfile(folder, "positionStepCoderNorm.m"), step);

    % This repo's code first (not another checkout on the path), the copies above all of it.
    for sub = ["src", "tools", "tests", "config", "config/vehicle", "config/alloc", "config/ctrl", "config/estimator", ...
            "config/profiles", "config/env", "config/power"]
        addpath(fullfile(root, sub));
    end
    addpath(folder);
    for name = ["positionStepCoderNorm", "positionControlCoderNorm", "coderNorm"]
        assert(startsWith(which(name), folder), "coder_norm_gap: %s must come from the temporary folder.", name);
    end
    cfg = runLoopGoldenTest.firstFlight();
    [a, events] = run_loop(cfg);
    schedule = models.firstFlightSchedule();
    row = [schedule.block] == "mc_pos_control";
    schedule(row).call = replaceOnce(schedule(row).call, "models.positionControlStep(", "positionStepCoderNorm(");
    b = run_loop(cfg, schedule);
    d = max(abs(a.motor_cmd_rad_s - b.motor_cmd_rad_s), [], 2);
    k = find(diff(a.in_contact) > 0 & events.sequence_taken_off(1:end - 1), 1) + 1;
    if isempty(k)
        k = numel(d) + 1;
    end
    first = find(d > 1e-9, 1);
    gap = struct("before", max([0; d(1:k - 1)]), "after", max([0; d(k:end)]), "first_over_1e9_s", NaN);
    if ~isempty(first)
        gap.first_over_1e9_s = a.time_s(first);
    end
    fprintf("Coder norm in positionControl: command gap %.3g rad/s before the touchdown, %.3g after, first > 1e-9 " ...
        + "at %.4f s\n", gap.before, gap.after, gap.first_over_1e9_s);
end

function teardown(previous, folder)
    path(previous);
    if isfolder(folder)
        rmdir(folder, "s");
    end
end

function text = replaceOnce(text, old, new)
    if count(text, old) ~= 1
        error("coder_norm_gap:source", "expected one '%s'.", old);
    end
    text = replace(text, old, new);
end

function writeFile(file, text)
    fid = fopen(file, "w");
    if fid < 0
        error("coder_norm_gap:write", "cannot write %s.", file);
    end
    closer = onCleanup(@() fclose(fid));
    fprintf(fid, "%s", text);
end
