function p = flown_parameters(m, out)
%FLOWN_PARAMETERS The parameters p a flight of the open model was flown with (issue #322).
%   flown_parameters(m) notes the p in the model workspace. canvas_values calls it, so every flight does it in its InitFcn;
%   a call for a choice in Settings or for an update of the diagram notes nothing.
%   p = flown_parameters(m, out) returns the p noted while the flight of out was initialized. Simulink gives the start in
%   whole seconds, so the search is up to one second wider.
%   The notes last as long as the MATLAB session. The present p and the warning flown_parameters:unknown come back for a flight
%   without a note (from a file, of another model, after "clear all", a later run under Fast Restart, which compiles only once)
%   and for one that fits notes of different p.
%   A p that a Simulink.SimulationInput sets for one run acts after the InitFcn and is not seen here.
    persistent notes
    if isempty(notes), notes = struct("model", {}, "time", {}, "p", {}); end
    m = string(m);
    if nargin < 2
        if any(string(get_param(m, "SimulationStatus")) == ["stopped", "updating", "compiled", "paused"]), return, end   % no start of a flight
        p = getVariable(get_param(m, "ModelWorkspace"), "p");
        if ~isempty(notes) && isequal(notes(end).p, p), p = notes(end).p; end   % one copy in memory for flights with the same p
        notes(end + 1) = struct("model", m, "time", datetime("now"), "p", p);
        return
    end
    clock = out.SimulationMetadata.TimingInfo;
    second = @(text) datetime(text, "InputFormat", "yyyy-MM-dd HH:mm:ss");
    start = second(clock.WallClockTimestampStart);
    latest = start + seconds(1 + clock.InitializationElapsedWallTime);
    times = [NaT, notes.time];
    own = find(["", notes.model] == m & times >= start & times < latest) - 1;
    if string(out.SimulationMetadata.ModelInfo.ModelName) ~= m, own = []; end   % a result of another model
    if isempty(own) || ~all(arrayfun(@(i) isequal(notes(i).p, notes(own(1)).p), own))
        warning("flown_parameters:unknown", "The parameters of this flight are not known: it is shown with the present ones.");
        p = getVariable(get_param(m, "ModelWorkspace"), "p");
    else
        p = notes(own(1)).p;
    end
end
