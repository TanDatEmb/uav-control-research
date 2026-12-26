function p = flown_parameters(m, out)
%FLOWN_PARAMETERS The parameters p a flight of the open model was flown with (issue #322).
%   flown_parameters(m) notes the p in the model workspace. canvas_values calls it, so every flight does it in its InitFcn;
%   a call for a choice in Settings or for an update of the diagram notes nothing.
%   p = flown_parameters(m, out) returns the p noted while the flight of out was initialized. Simulink gives the start in
%   whole seconds, so the search is up to one second wider.
%   The notes last as long as the MATLAB session. The present p and the warning flown_parameters:unknown come back for a flight
%   without a note (from a file, of another model, after "clear all", a later run under Fast Restart, which compiles only once),
%   for one whose note was deleted and for one that fits notes of different p.
%   The notes keep p in files of a temporary folder, not in memory: p holds enum values, and a value in memory keeps its class
%   loaded after the project is closed. The folder goes with the notes.
%   A p that a Simulink.SimulationInput sets for one run acts after the InitFcn and is not seen here.
    persistent notes folder cleanup   % cleanup deletes the folder at "clear" and at the end of the session
    if isempty(notes), notes = struct("model", {}, "time", {}, "file", {}); end
    m = string(m);
    if nargin < 2
        if any(string(get_param(m, "SimulationStatus")) == ["stopped", "updating", "compiled", "paused"]), return, end   % no start of a flight
        p = getVariable(get_param(m, "ModelWorkspace"), "p");
        if ~isempty(notes) && isequaln(read(notes(end)), p)
            file = notes(end).file;   % one file for flights with the same p
        else
            if isempty(folder) || ~isfolder(folder)   % the system may empty its temporary folder during a long session
                folder = tempname + "_flown_" + matlabProcessID;
                mkdir(folder);
                cleanup = onCleanup(@() remove(folder));
            end
            file = fullfile(folder, "p" + (numel(notes) + 1) + ".mat");
            save(file, "p", "-v7");
        end
        notes(end + 1) = struct("model", m, "time", datetime("now"), "file", file);
        return
    end
    clock = out.SimulationMetadata.TimingInfo;
    second = @(text) datetime(text, "InputFormat", "yyyy-MM-dd HH:mm:ss");
    start = second(clock.WallClockTimestampStart);
    latest = start + seconds(1 + clock.InitializationElapsedWallTime);
    times = [NaT, notes.time];
    own = find(["", notes.model] == m & times >= start & times < latest) - 1;
    if string(out.SimulationMetadata.ModelInfo.ModelName) ~= m, own = []; end   % a result of another model
    p = [];
    if ~isempty(own), p = read(notes(own(1))); end
    if isempty(p) || ~all(arrayfun(@(i) isequaln(read(notes(i)), p), own(2:end)))
        warning("flown_parameters:unknown", "The parameters of this flight are not known: it is shown with the present ones.");
        p = getVariable(get_param(m, "ModelWorkspace"), "p");
    end
end

function p = read(note)
    % [] when the file is gone.
    p = [];
    if isfile(note.file), p = load(note.file, "p").p; end
end

function remove(folder)
    if isfolder(folder), rmdir(folder, "s"); end
end
