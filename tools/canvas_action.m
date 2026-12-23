function canvas_action(what, m)
%CANVAS_ACTION Buttons and links on the canvas of the model: monitor, charts, home (pages, fitted to the window), watch (real time
%   with the 3D view), fast (full speed), mission, vehicle, gains (open the
%   file with these values), analyze (all charts and numbers of the last flight in one window).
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
            set_param(m, "EnablePacing", "on", "PacingRate", 1, "SimulationCommand", "start");
        case "view", openView(m);
        case "listen"   % at the start of each run, set by openView
            listener = add_exec_event_listener(m + "/monitor/signals/flight_readout", "PostOutputs", ...
                @(block, ~) viz.liveView("draw", double(block.OutputPort(21).Data)));
        case "fast"
            set_param(m, "EnablePacing", "off", "StartFcn", "", "SimulationCommand", "start");
        case "mission", edit(fullfile(root, "config", "scenario_first_flight.m"));
        case "vehicle", edit(fullfile(root, "config", "vehicle", "rigid_body_params.m"));
        case "gains", edit(fullfile(root, "config", "ctrl", "px4_default_gains.m"));
        case "analyze"
            assert(evalin("base", "exist('out', 'var')") == 1, "canvas_action:noFlight", "Fly first: no result in the workspace.");
            w = get_param(m, "ModelWorkspace");
            start = struct("rotor_telemetry", struct("rotor_speed_rad_s", nan(12, 1)));   % the charts do not read the initial speed
            viz.flightAnalysis(flight_log(evalin("base", "out"), w.getVariable("p"), start), w.getVariable("p"), Visible = true);
    end
end

function openView(m)
    % The 3D view follows the simulation: a listener reads one block output, nothing is written to the model but StartFcn.
    p = get_param(m, "ModelWorkspace").getVariable("p");
    viz.liveView("open", [], [p.rotor.position_frd_m], [p.rotor.spin_dir], frames.radPerSecToRpm(p.propulsion.SIM_GZ_EC_MAX));
    set_param(m, "StartFcn", "canvas_action('listen', '" + m + "')");
end

function page(s)
    open_system(s);
    set_param(s, "ZoomFactor", "FitSystem");
end
