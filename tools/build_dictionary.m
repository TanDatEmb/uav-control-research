function build_dictionary(root)
%BUILD_DICTIONARY Generate model_data.sldd from icd/ and config/ (ADR-0001 D7).
%   The project runs it at startup; the .sldd is generated and never committed.
%   Every .m file under config/ (but config/px4/ and config/scenario/) is a zero-argument function returning a scalar struct;
%   each field becomes one dictionary entry. config/ may be absent. Buses come from icd/ only.
%   The Simulink.Signal objects of the model lines come from models.signalObjects when root/src has it (ADR-0006 D78),
%   and the selectors and conditions of the Variant Subsystems, at L0, from tools/variant_sets.m (ADR-0006 D77).
%   root/src (when present) is on the path while the entries are built and stored, so config values of the
%   enumeration classes in src/ (e.g. propulsion.PropellerModel, ADR-0005 D31) resolve with the project closed;
%   the caller's path is restored afterwards.
%   build_dictionary(root) builds the dictionary of another repo root.

    if nargin < 1
        if feature("isdmlworker")   % getCurrentWorker is still empty while a worker starts
            return   % project startup on a pool worker: the session that owns the pool has built the file, and the
        end          % workers would replace it under each other (issue #100)
        root = fileparts(fileparts(mfilename("fullpath")));
    end
    [found, info] = fileattrib(root);   % absolute path: dir() returns absolute folders
    if found && info.directory
        root = info.Name;
    end
    name = "model_data.sldd";
    file = fullfile(root, name);

    % Remove the old file first: a failed build must not leave stale data behind.
    % closeAll matches by file name, so it also covers a copy opened from another folder.
    Simulink.data.dictionary.closeAll(name, "-discard");
    if isfile(file)
        delete(file);
    end
    origPath = path;
    restorePath = onCleanup(@() path(origPath));
    if isfolder(fullfile(root, "src"))
        addpath(fullfile(root, "src"));   % enums of the config values; on top, so this root's src wins
    end
    entries = collectEntries(root);

    dictionary = Simulink.data.dictionary.create(file);
    try
        section = getSection(dictionary, "Design Data");
        for entry = reshape(string(fieldnames(entries)), 1, [])
            addEntry(section, char(entry), entries.(entry));
        end
        if isfile(fullfile(root, "src", "+models", "signalObjects.m"))
            signals = models.signalObjects();
            for entry = reshape(string(fieldnames(signals)), 1, [])
                addEntry(section, char(entry), signals.(entry));   % errors on a name that config/ or icd/ already uses
            end
        end
        if all(isfile(fullfile(root, "src", ["+propulsion/PropellerModel.m", "+propulsion/MotorModel.m", ...
                "+propulsion/EscModel.m", "+propulsion/RotorBodyModel.m", "+env/AtmosphereModel.m", ...
                "+power/BatteryModel.m"])))   % enums of the sets
            defaults = variant_sets().x500_L0;
            for part = reshape(string(fieldnames(defaults)), 1, [])
                variant_selector(section, part, defaults.(part));
            end
        end
        saveChanges(dictionary);
        close(dictionary);
    catch failure
        Simulink.data.dictionary.closeAll(name, "-discard");
        delete(file);
        rethrow(failure);
    end
end

function entries = collectEntries(root)
    % icd/ and config/ are on the path only while the entries are collected; root/src stays for the whole build.
    innerPath = path;
    restoreInner = onCleanup(@() path(innerPath));

    % Without this, a missing file would silently resolve to another icd_buses on the path.
    if ~isfile(fullfile(root, "icd", "icd_buses.m"))
        error("build_dictionary:noIcd", "icd/icd_buses.m is missing");
    end
    addpath(fullfile(root, "icd"));
    entries = icd_buses();

    files = dir(fullfile(root, "config", "**", "*.m"));
    % Not model data: config/px4/ holds the PX4 parameter manifest (a table) and its checker (takes an argument),
    % config/scenario/ the case arrays of tools/run_campaign.m (ADR-0006 D56).
    for skipped = string(fullfile(root, "config", ["px4", "scenario"]))
        files(arrayfun(@(f) string(f.folder) == skipped || startsWith(string(f.folder), skipped + filesep), files)) = [];
    end
    folders = unique(string({files.folder}));
    if ~isempty(folders), addpath(folders{:}); end   % all of them first: a file may read another (profiles/x500_corrected.m)
    for k = 1:numel(files)
        [~, fn] = fileparts(files(k).name);
        values = feval(fn);
        source = fullfile(files(k).folder, files(k).name);
        if ~isstruct(values) || ~isscalar(values)
            error("build_dictionary:config", "%s must return a scalar struct.", source);
        end
        for field = reshape(string(fieldnames(values)), 1, [])
            if isfield(entries, field)
                error("build_dictionary:duplicate", "%s: entry '%s' is already defined.", ...
                    source, field);
            end
            if isa(values.(field), "Simulink.Bus")
                error("build_dictionary:config", "%s: '%s' is a bus; buses belong to icd/.", ...
                    source, field);
            end
            entries.(field) = values.(field);
        end
    end
end
