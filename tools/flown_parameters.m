function [p, k, known] = flown_parameters(m, out)
%FLOWN_PARAMETERS The parameters p and the gains k a flight of the open model was flown with (issues #322, #358).
%   flown_parameters(m) notes p and k of the model workspace. canvas_values calls it, so every flight does it in its InitFcn;
%   a call for a choice in Settings or for an update of the diagram notes nothing.
%   [p, k, known] = flown_parameters(m, out) returns the p and k (the struct inside the parameter, as at the start of the run:
%   a slider moved during the run is not seen) noted while the flight of out was initialized. Simulink gives the start in
%   whole seconds, so the search is up to one second wider. known is false when the present p and k come back instead.
%   The notes last as long as the MATLAB session. The present p and the warning flown_parameters:unknown come back for a flight
%   without a note (from a file, of another model, after "clear all", a later run under Fast Restart, which compiles only once),
%   for one whose note was deleted and for one that fits notes of different p or k.
%   The notes keep p in files of a temporary folder, not in memory: p holds enum values, and a value in memory keeps its class
%   loaded after the project is closed. The folder goes with the notes.
%   A p that a Simulink.SimulationInput sets for one run acts after the InitFcn and is not seen here.
    persistent notes folder cleanup   % cleanup deletes the folder at "clear" and at the end of the session
    if isempty(notes), notes = struct("model", {}, "time", {}, "file", {}); end
    m = string(m);
    if nargin < 2
        if any(string(get_param(m, "SimulationStatus")) == ["stopped", "updating", "compiled", "paused"]), return, end   % no start of a flight
        p = model_p(m);
        k = model_k(m);
        if ~isempty(notes) && isequaln(read(notes(end)), struct("p", p, "k", k))
            file = notes(end).file;   % one file for flights with the same p and k
        else
            if isempty(folder) || ~isfolder(folder)   % the system may empty its temporary folder during a long session
                folder = tempname + "_flown_" + matlabProcessID;
                mkdir(folder);
                cleanup = onCleanup(@() remove(folder));
            end
            file = fullfile(folder, "p" + (numel(notes) + 1) + ".mat");
            save(file, "p", "k", "-v7");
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
    flown = [];
    if ~isempty(own), flown = read(notes(own(1))); end
    known = ~isempty(flown) && all(arrayfun(@(i) isequaln(read(notes(i)), flown), own(2:end)));
    if known
        p = flown.p; k = flown.k;
    else
        warning("flown_parameters:unknown", "The parameters of this flight are not known: it is shown with the present ones.");
        p = model_p(m); k = model_k(m);
    end
end

function flown = read(note)
    % A struct with p and k, [] when the file is gone.
    flown = [];
    if isfile(note.file), flown = load(note.file, "p", "k"); end
end

function k = model_k(m)
    k = getVariable(get_param(m, "ModelWorkspace"), "k");
    if isa(k, "Simulink.Parameter"), k = k.Value; end
end

function remove(folder)
    if isfolder(folder), rmdir(folder, "s"); end
end
