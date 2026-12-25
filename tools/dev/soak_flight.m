function soak_flight(outFile, maxMinutes, intervalS, tableMinutes, wrapNoise)
%SOAK_FLIGHT Real-time flight with StopTime inf, to see how long MATLAB lives (issue #260). Dev job, not part of check.
%   soak_flight(outFile, maxMinutes, intervalS) runs "Fly in real time" (tools/canvas_action.m, action watch: monitor page and 3D view
%   open) of models/uav_first_flight.slx. The model file is never saved: StopTime and the scenario are changed in memory only.
%   Scenario: phase_end_s(3) = 1e9 s, so the flight stays in the last position phase (2 m north, 3 m up) and never lands.
%   Every intervalS s one CSV line goes to outFile (closed after each line, so a crash keeps it): wall s, simulated s, lag s,
%   MATLAB RSS and swap MB, machine MemAvailable and swap used MB, cgroup memory MB, status, then the last view of
%   viz.flightReadout (north, east, height m, roll pitch yaw deg, bus voltage V, takeoff state).
%   The run is stopped by the script after maxMinutes (the caller then exits MATLAB); nothing else stops it.
    if nargin < 5, wrapNoise = false; end   % true: the noise column wraps around (proposed product fix), in memory only
    if nargin < 4, tableMinutes = 0; end   % > 0: the wind table of the scenario covers that many minutes (default: 1, as the model)
    root = fileparts(fileparts(fileparts(mfilename("fullpath"))));
    sldiagviewer.diary(char(strrep(outFile, ".csv", "_diagnostics.txt")));   % every Simulink message, also the one of a stop
    cd(root);
    if isempty(matlab.project.rootProject), openProject(root); end
    m = "uav_first_flight";
    cleanup = onCleanup(@() closeAll(m)); %#ok<NASGU> % whatever happens: stop, no save, close
    load_system(fullfile(root, "models", m + ".slx"));
    ws = get_param(m, "ModelWorkspace");
    [~, ~, cfg] = models.firstFlightSetup();   % the cfg of the model itself
    cfg.flight_sequence.phase_end_s(3) = 1e9;
    if tableMinutes > 0, cfg.duration_s = 60 * tableMinutes; end   % sizes k.wind_white_noise; the model compiles again
    [~, ic, ~, k] = models.firstFlightSetup(cfg);   % same sizes as the model's own, so no structure change
    assignin(ws, "ic", models.tunableIc(ic)); assignin(ws, "k", models.tunable(k));
    if wrapNoise
        chart = find(sfroot, "-isa", "Stateflow.EMChart", "Path", m + "/scenario/g1/wind_noise");
        old = "k.wind_white_noise(:, round(time_inner_loop_s / p.dt1) + 1)";
        assert(contains(chart.Script, old), "soak_flight:noise", "the wind_noise block has another expression.");
        chart.Script = strrep(chart.Script, old, "k.wind_white_noise(:, mod(round(time_inner_loop_s / p.dt1), size(k.wind_white_noise, 2)) + 1)");
    end
    set_param(m, "StopTime", "inf"); set_param(m, "Dirty", "off");
    fprintf("soak_flight: StopTime %s, phase_end_s %s\n", get_param(m, "StopTime"), mat2str(cfg.flight_sequence.phase_end_s));

    fid = fopen(outFile, "a");
    fprintf(fid, "wall_s,sim_s,lag_s,matlab_rss_mb,matlab_swap_mb,mem_avail_mb,swap_used_mb,cgroup_mb,status,north_m,east_m,height_m,roll_deg,pitch_deg,yaw_deg,vbus_v,takeoff\n");
    fclose(fid);
    setappdata(0, "soak_view", []);
    canvas_action("monitor", m);
    canvas_action("watch", m);   % opens the 3D view, sets pacing 1, starts the run
    pacer = add_exec_event_listener(m + "/monitor/signals/flight_readout", "PostOutputs", ...
        @(b, ~) setappdata(0, "soak_view", double(b.OutputPort(21).Data))); %#ok<NASGU>
    t0 = tic; first = [];
    while true
        pause(intervalS);
        status = string(get_param(m, "SimulationStatus"));
        wall = toc(t0); sim = get_param(m, "SimulationTime");
        if isempty(first) && sim > 0, first = wall - sim; end   % the compile before the first step is not lag
        if isempty(first), lag = NaN; else, lag = wall - first - sim; end
        v = getappdata(0, "soak_view"); if isempty(v), v = nan(21, 1); end
        [rss, swap] = procMem("/proc/self/status");
        [avail, swapUsed] = machineMem();
        fid = fopen(outFile, "a");
        fprintf(fid, "%.1f,%.3f,%.3f,%.1f,%.1f,%.0f,%.0f,%.0f,%s,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f,%.2f,%d\n", wall, sim, lag, rss, swap, ...
            avail, swapUsed, cgroupMem(), status, v(2), v(3), -v(4), v(19), v(20), v(21), v(17), v(16));
        fclose(fid);
        if status ~= "running" && status ~= "initializing" && status ~= "compiling", break, end
        if wall > 60 * maxMinutes, set_param(m, "SimulationCommand", "stop"); pause(3); fprintf("soak_flight: stopped by the script at the time limit\n"); break, end
    end
    pause(20);   % time for an error window to be photographed by the caller
    fprintf("soak_flight: last status %s, sim %.3f s, wall %.1f s\n", get_param(m, "SimulationStatus"), get_param(m, "SimulationTime"), toc(t0));
    sldiagviewer.diary("off");
    reload(ws);   % drop the in-memory k and ic: without it, closing MATLAB asks "model workspace out of sync"
end

function [rss, swap] = procMem(file)
    txt = fileread(file);
    rss = kb(txt, "VmRSS") / 1024; swap = kb(txt, "VmSwap") / 1024;
end

function x = kb(txt, name)
    t = regexp(txt, name + ":\s+(\d+)", "tokens", "once");
    x = str2double(t{1});
end

function [avail, swapUsed] = machineMem()
    txt = fileread("/proc/meminfo");
    avail = kb(txt, "MemAvailable") / 1024; swapUsed = (kb(txt, "SwapTotal") - kb(txt, "SwapFree")) / 1024;
end

function mb = cgroupMem()
    mb = NaN;
    try
        line = regexp(fileread("/proc/self/cgroup"), "0::(\S+)", "tokens", "once");
        mb = str2double(strtrim(fileread("/sys/fs/cgroup" + string(line{1}) + "/memory.current"))) / 1048576;
    catch
    end
end

function closeAll(m)
    % Stops the run, closes the model without saving (the file on disk is never written) and ends the diary.
    try, if bdIsLoaded(m), set_param(m, "SimulationCommand", "stop"); set_param(m, "Dirty", "off"); close_system(m, 0); end, catch, end
    try, sldiagviewer.diary("off"); catch, end
end
