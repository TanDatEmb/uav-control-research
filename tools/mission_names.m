function names = mission_names()
%MISSION_NAMES Flights in segments that the settings of the model offer: the files config/scenario/mission_*.m (issue #319).
%   Each file is a function without input that returns the struct of tools/mission_config.m.
    root = fileparts(fileparts(mfilename("fullpath")));
    names = sort(erase(string({dir(fullfile(root, "config", "scenario", "mission_*.m")).name}), ".m"));
end
