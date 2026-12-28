function canvas_action(what, m)
%CANVAS_ACTION Buttons and links on the canvas of the model: monitor, charts, home (pages, fitted to the window), watch (real time
%   with the 3D view, for one run: "done" at its end gives the model its own speed back), fast (full speed), settings (its dialog), guide, mission, vehicle, gains (open the
%   file with these values), analyze (all charts and numbers of the last flight in one window), replay (the last
%   flight in 3D, in real time), video (the same flight as a video in results/, from the command line; it takes about as
%   long as the flight and MATLAB waits for it).
    persistent listener %#ok<PUSE> % kept alive for the run
    if nargin < 2, m = bdroot; end
    m = string(m);
    root = fileparts(fileparts(mfilename("fullpath")));   % config/ subfolders are not on the project path
    switch what
        case "monitor", page(m + "/monitor");
        case "charts", page(m + "/flight_analysis");
        case "home", page(m);
        case "watch"
            openView(m);
            keepClean(m, "EnablePacing", "on", "PacingRate", 1);
            set_param(m, "SimulationCommand", "start");
        case "view", openView(m);
        case "listen"   % at the start of each run, set by openView
            viz.liveView("start");
            listener = add_exec_event_listener(m + "/monitor/signals/flight_readout", "PostOutputs", ...
                @(block, ~) follow(block));
        case "done", listener = []; viz.liveView("finish"); keepClean(m, "EnablePacing", "off", "StartFcn", "", "StopFcn", "");
        case "fast"
            canvas_action("done", m);
            set_param(m, "SimulationCommand", "start");
        case "mission", edit(fullfile(root, "config", "scenario_first_flight.m"));
        case "vehicle", edit(fullfile(root, "config", "vehicle", "rigid_body_params.m"));
        case "settings", settings_dialog(m);
        case "gains", edit(fullfile(root, "config", "ctrl", "px4_default_gains.m"));
        case "guide", open(fullfile(root, "docs", "SIMULINK_GUIDE.md"));
        case "replay"
            [log, p] = lastFlight(m);
            viz.replay3d(log, p.rotor, Visible = true);
        case "video"
            [log, p] = lastFlight(m);
            [~, file] = viz.replay3d(log, p.rotor, fullfile(root, "results", "replay_last_run.mp4"));
            fprintf("Video: %s\n", file);
        case "analyze"
            [log, p] = lastFlight(m);
            k = get_param(m, "ModelWorkspace").getVariable("k").Value;
            viz.flightAnalysis(log, p, Visible = true, HoverThrust = k.gains.MPC_THR_HOVER);
        otherwise, error("canvas_action:unknown", "No action %s.", what);
    end
end

function [log, p] = lastFlight(m)
    % The run that the Run button left in the workspace. The Stop button ends a run early: then it has fewer steps than p.n_steps.
    assert(evalin("base", "exist('out', 'var')") == 1, "canvas_action:noFlight", "Fly first: no result in the workspace.");
    out = evalin("base", "out");
    p = struct();
    if isempty(out.ErrorMessage)   % flight_log reports a failed run
        p = flown_parameters(m, out);
        time = out.logsout.get("x_k").Values.Time;
        assert(time(end) >= 0.1, "canvas_action:tooShort", "The flight ended after %.3f s: too short to show.", time(end));
        p.n_steps = numel(time) - 1;
    end
    start = struct("rotor_telemetry", struct("rotor_speed_rad_s", nan(12, 1)));   % the initial speed is not shown
    log = flight_log(out, p, start);
end

function openView(m)
    % The 3D view follows the simulation: a listener reads one block output, the two callbacks last for one run and are never saved.
    p = get_param(m, "ModelWorkspace").getVariable("p");
    viz.liveView("open", [], [p.rotor.position_frd_m], [p.rotor.spin_dir], ...
        frames.radPerSecToRpm(p.propulsion.SIM_GZ_EC_MAX * max([p.rotor.omega_max_scale])));
    keepClean(m, "StartFcn", "canvas_action('listen', '" + m + "')", "StopFcn", "canvas_action('done', '" + m + "')");
end

function follow(block)
    % One sample for the 3D view. The first tick of the Dashboard, 0.25 or 0.5 s of wall time after the start, expands the logged
    % vector signals in the Simulation Data Inspector and holds the simulation for about 1.4 s (#316). The wait at t = 0 lets that
    % happen before the vehicle moves; the clock of the view starts after it.
    viz.liveView("draw", double(block.OutputPort(21).Data));
    if block.CurrentTime == 0, pause(0.6); viz.liveView("start"); end
end

function keepClean(m, varargin)
    % Set parameters of the open model without marking it as changed.
    dirty = get_param(m, "Dirty");
    set_param(m, varargin{:});
    set_param(m, "Dirty", dirty);
end

function page(s)
    open_system(s);
    drawnow   % without it, or with "nocallbacks", the fit uses the window size of the last visit to this page
    set_param(s, "ZoomFactor", "FitSystem");
end
