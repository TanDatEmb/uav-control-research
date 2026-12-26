function p = flown_parameters(m, out)
%FLOWN_PARAMETERS The parameters p a flight of the open model was flown with (issue #322).
%   flown_parameters(m) notes the p in the model workspace. canvas_values calls it, so every flight does it in its InitFcn;
%   a call for a choice in Settings or for an update of the diagram notes nothing.
%   p = flown_parameters(m, out) returns the p noted between the start and the end of the flight of out. Simulink gives both in
%   whole seconds: with two flights in one second it is the p of the later one.
%   The notes last as long as the MATLAB session. A result without a note (from a file, after "clear all", or a second run under
%   Fast Restart) gets the present p and the warning flown_parameters:unknown. A p that a Simulink.SimulationInput sets for one
%   run is not seen.
    persistent notes
    if isempty(notes), notes = struct("model", {}, "time", {}, "p", {}); end
    m = string(m);
    if nargin < 2
        if any(string(get_param(m, "SimulationStatus")) == ["stopped", "updating"]), return, end
        p = getVariable(get_param(m, "ModelWorkspace"), "p");
        if ~isempty(notes) && isequal(notes(end).p, p), p = notes(end).p; end   % one copy in memory for flights with the same p
        notes(end + 1) = struct("model", m, "time", datetime("now"), "p", p);
        return
    end
    clock = out.SimulationMetadata.TimingInfo;
    second = @(text) datetime(text, "InputFormat", "yyyy-MM-dd HH:mm:ss");
    times = [NaT, notes.time];
    own = find(["", notes.model] == m & times >= second(clock.WallClockTimestampStart) & ...
        times < second(clock.WallClockTimestampStop) + seconds(1), 1, "last") - 1;
    if isempty(own)
        warning("flown_parameters:unknown", "The parameters of this flight are not known: it is shown with the present ones.");
        p = getVariable(get_param(m, "ModelWorkspace"), "p");
    else
        p = notes(own).p;
    end
end
