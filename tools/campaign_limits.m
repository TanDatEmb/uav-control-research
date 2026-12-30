function limits = campaign_limits(setup)
%CAMPAIGN_LIMITS The limit table of a campaign (issue #357): docs/requirements.csv, with the limits of a gain set where it has its own.
%   limits = campaign_limits() or campaign_limits("") reads docs/requirements.csv, as it is.
%   limits = campaign_limits(setup) takes the file as it is, then replaces the limit of each id that config/scenario/limits_<setup>.m
%   lists (fields id, limit); the other columns and rows are those of the file. Needs config/scenario on the path.
%   Error id: run_campaign:cases (no limits file for the setup, an id that is not in docs/requirements.csv or is listed twice, a limit that
%   is not finite or that is looser than the file).
    if nargin < 1, setup = ""; end
    root = fileparts(fileparts(mfilename("fullpath")));
    limits = readtable(fullfile(root, "docs", "requirements.csv"), "TextType", "string", "Delimiter", ",");
    if setup == ""
        return
    end
    name = "limits_" + setup;
    if exist(name, "file") ~= 2
        error("run_campaign:cases", "No limits for the setup %s: %s.m is missing in config/scenario.", setup, name);
    end
    own = feval(name).(name);
    if numel(unique(own.id)) ~= numel(own.id) || numel(unique(limits.id)) ~= numel(limits.id) || numel(own.limit) ~= numel(own.id) ...
            || ~all(isfinite(own.limit))
        error("run_campaign:cases", "%s: ids must be unique and each have a finite limit.", name);
    end
    [found, row] = ismember(own.id, limits.id);
    if ~all(found)
        error("run_campaign:cases", "%s lists %s, which is not in docs/requirements.csv.", name, strjoin(own.id(~found), ", "));
    end
    side = limits.side(row);
    looser = (side ~= "min" & own.limit > limits.limit(row)) | (side == "min" & own.limit < limits.limit(row));
    if any(looser)
        error("run_campaign:cases", "%s loosens %s; a set may only tighten the limits of docs/requirements.csv.", name, strjoin(own.id(looser), ", "));
    end
    limits.limit(row) = own.limit;
end
