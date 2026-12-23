classdef sharedFlight
    % Expensive results that several tests compute from the same code and config, kept for this MATLAB session (issue #148).
    %   [log, events] = sharedFlight.loop(cfg)    the outputs of tools/run_loop.m
    %   [log, wall_s] = sharedFlight.model(cfg)   the log of tools/run_flight.m on the committed model; wall_s is the wall time
    %                                             of the call, model load and compile from an empty cache folder included
    %   folder = sharedFlight.cache()             a Simulink cache folder for tests that do not check a cold compile
    % A result comes back only while everything it was made from is the same; otherwise the flight runs again:
    %   code     path and content of every function of src/, icd/, config/ and tools/ as MATLAB resolves it now, so a changed
    %            file counts and a copy earlier on the path too
    %   config   every output of models.loopSetup (loop) or models.firstFlightSetup (model) for the cfg, by value and class
    %   model    content of models/uav_first_flight.slx and of the entries of model_data.sldd
    % A model or dictionary with unsaved changes flies on its own; that result is not kept. Only the last flight of each kind is
    % kept (memory). A test that changes the schedule or the model file calls run_loop or run_flight itself.
    % loop(cfg, fly) and model(cfg, fly) take another function for the flight, with results of its own (tests/sharedFlightTest.m).

    properties (Constant, Access = private)
        Model = "uav_first_flight"
        Root = string(fileparts(fileparts(mfilename("fullpath"))))
    end

    methods (Static)
        function [log, events] = loop(cfg, fly)
            if nargin < 2, fly = @run_loop; end
            key = {sharedFlight.code(), sharedFlight.setup("models.loopSetup", cfg)};
            [found, value] = sharedFlight.recall("loop " + func2str(fly), key);
            if ~found
                [value.log, value.events] = fly(cfg);
                sharedFlight.recall("loop " + func2str(fly), key, value);
            end
            log = value.log;
            events = value.events;
        end

        function [log, wall_s] = model(cfg, fly)
            if nargin < 2, fly = @run_flight; end
            if sharedFlight.hasUnsavedChanges()
                clock = tic;
                log = fly(cfg);
                wall_s = toc(clock);
                return
            end
            made = sharedFlight.modelCode();
            key = {made, sharedFlight.setup("models.firstFlightSetup", cfg)};
            [found, value] = sharedFlight.recall("model " + func2str(fly), key);
            if ~found
                folder = sharedFlight.newFolder();
                value = sharedFlight.coldFlight(cfg, fly, folder);
                sharedFlight.recall("model " + func2str(fly), key, value);
                sharedFlight.recall("cache", {made}, folder);   % the compiled model serves the other tests
            end
            log = value.log;
            wall_s = value.wall_s;
        end

        function folder = cache()
            if sharedFlight.hasUnsavedChanges()   % what this model compiles to is not kept
                folder = sharedFlight.newFolder();
                return
            end
            key = {sharedFlight.modelCode()};
            [found, folder] = sharedFlight.recall("cache", key);
            if ~found
                folder = sharedFlight.newFolder();
                sharedFlight.recall("cache", key, folder);
            end
        end
    end

    methods (Static, Access = private)
        function [found, value] = recall(name, key, value)
            % recall(name, key) looks up, recall(name, key, value) replaces the one result kept under name.
            % In the application data of the session: a test that takes tests/ off the path clears this class and its variables.
            kept = getappdata(groot, "sharedFlight");
            if isempty(kept), kept = struct("name", {}, "key", {}, "value", {}); end
            at = string({kept.name}) == name;
            if nargin > 2
                kept(at) = [];
                kept(end + 1) = struct("name", name, "key", {key}, "value", {value});
                setappdata(groot, "sharedFlight", kept);
                found = true;
                return
            end
            found = any(at) && sharedFlight.same(kept(at).key, key);
            value = [];
            if found, value = kept(at).value; end
        end

        function folder = newFolder()
            % Deleted when the session ends.
            folder = string(tempname);
            mkdir(folder);
            cleaners = getappdata(groot, "sharedFlightFolders");
            cleaners{end + 1} = onCleanup(@() isfolder(folder) && rmdir(folder, "s"));
            setappdata(groot, "sharedFlightFolders", cleaners);
        end

        function remove(folder)
            if isfolder(folder), rmdir(folder, "s"); end
        end

        function value = coldFlight(cfg, fly, folder)
            wasLoaded = bdIsLoaded(sharedFlight.Model);
            sharedFlight.close();
            before = Simulink.fileGenControl("getConfig");
            restore = onCleanup(@() sharedFlight.putBack(before, wasLoaded));
            Simulink.fileGenControl("set", "CacheFolder", folder, "CodeGenFolder", folder);
            clock = tic;
            value.log = fly(cfg);
            value.wall_s = toc(clock);
        end

        function putBack(before, wasLoaded)
            if ~wasLoaded, sharedFlight.close(); end   % before the folders change
            Simulink.fileGenControl("set", "CacheFolder", before.CacheFolder, "CodeGenFolder", before.CodeGenFolder);
        end

        function close()
            if bdIsLoaded(sharedFlight.Model), close_system(sharedFlight.Model, 0); end
        end

        function tf = hasUnsavedChanges()
            % Also a model under Fast Restart, a model loaded from another file (run_flight rejects that one) and an open
            % dictionary that is not the one on the path: Simulink uses the open one.
            tf = false;
            if bdIsLoaded(sharedFlight.Model)
                tf = string(get_param(sharedFlight.Model, "Dirty")) == "on" ...
                    || string(get_param(sharedFlight.Model, "FastRestart")) == "on" ...
                    || string(get_param(sharedFlight.Model, "FileName")) ~= sharedFlight.modelFile();
            end
            for file = reshape(string(Simulink.data.dictionary.getOpenDictionaryPaths("model_data.sldd")), 1, [])
                tf = tf || file ~= string(which("model_data.sldd")) || Simulink.data.dictionary.open(file).HasUnsavedChanges;
            end
        end

        function file = modelFile()
            file = fullfile(sharedFlight.Root, "models", sharedFlight.Model + ".slx");
        end

        function out = setup(name, cfg)
            out = cell(1, nargout(name));
            [out{:}] = feval(name, cfg);
            out = sharedFlight.plain(out);
        end

        function value = plain(value)
            % Enum members (the model levels) by name. A kept object would keep its class loaded for the rest of the session, also
            % with src/ off the path (tests/projectTest.m needs it gone).
            if isenum(value)
                value = struct("enum_class", class(value), "enum_member", {string(value)});
            elseif isstruct(value)
                for name = string(fieldnames(value))'
                    for k = 1:numel(value)
                        value(k).(name) = sharedFlight.plain(value(k).(name));
                    end
                end
            elseif iscell(value)
                value = cellfun(@sharedFlight.plain, value, "UniformOutput", false);
            else
                assert(~isobject(value) || ~startsWith(which(class(value)), sharedFlight.Root + filesep), ...
                    "sharedFlight:object", "a %s cannot be part of a key", class(value));
            end
        end

        function text = modelCode()
            text = [sharedFlight.code(), sharedFlight.content(sharedFlight.modelFile()), sharedFlight.dictionary()];
        end

        function text = dictionary()
            % The entries without what every build writes anew: identifiers and times.
            text = "";
            file = which("model_data.sldd");
            if isempty(file), return, end
            folder = string(tempname);
            cleaner = onCleanup(@() sharedFlight.remove(folder));
            unzip(file, folder);
            parts = dir(fullfile(folder, "data", "**", "*.*"));
            for part = parts(~[parts.isdir])'
                text = text + part.name + newline + sharedFlight.content(fullfile(part.folder, part.name));
            end
            text = regexprep(text, "<P Name=""(UUID|LastMod)""[^>]*>[^<]*</P>", "");
        end

        function text = code()
            files = [dir(fullfile(sharedFlight.Root, "src", "**", "*.m")); dir(fullfile(sharedFlight.Root, "icd", "**", "*.m")); ...
                dir(fullfile(sharedFlight.Root, "config", "**", "*.m")); dir(fullfile(sharedFlight.Root, "tools", "*.m"))];
            files = files(~[files.isdir]);
            text = strings(2, numel(files));
            for k = 1:numel(files)
                file = string(fullfile(files(k).folder, files(k).name));
                within = extractAfter(file, sharedFlight.Root + filesep);
                if startsWith(within, ["src", "tools"] + filesep) && ~contains(within, filesep + "private" + filesep)
                    % config/ and icd/ act through the setup and the dictionary, whatever the path of the caller.
                    names = split(extractBefore(within, strlength(within) - 1), filesep);
                    file = string(which(join(erase(names(2:end), "+"), ".")));   % "" off the path: the flight would fail
                end
                text(1, k) = file;
                if file ~= "", text(2, k) = sharedFlight.content(file); end
            end
            text = reshape(text, 1, []);
        end

        function text = content(file)
            id = fopen(file);
            assert(id > 0, "sharedFlight:file", "cannot read %s", file);
            closer = onCleanup(@() fclose(id));
            text = string(fread(id, [1 Inf], "uint8=>char"));
        end

        function tf = same(a, b)
            % isequaln, but double(1) is not single(1) and "a" is not 'a'; the order of the fields does not count.
            tf = string(class(a)) == class(b) && isequal(size(a), size(b));
            if ~tf
                return
            elseif isstruct(a)
                names = sort(string(fieldnames(a)));
                tf = isequal(names, sort(string(fieldnames(b))));
                for name = names(1:end * tf)'
                    tf = tf && sharedFlight.same({a.(name)}, {b.(name)});
                end
            elseif iscell(a)
                tf = all(cellfun(@sharedFlight.same, a, b), "all");
            else
                tf = isequaln(a, b);
            end
        end
    end
end
