function entries = scenario_trim_hover()
%SCENARIO_TRIM_HOVER Trim hover in the air (issue #57, one dictionary entry): level, at rest, the rotors at hover speed and
%   the thrust held at the exact hover thrust; attitude loop closed, position loop open.
    entries.scenario_trim_hover = struct( ...
        "seed", 1, ...                          % reserved for the sensors of a later milestone
        "duration_s", 30, ...                   % s
        "position_ned_m", [0; 0; -10]);         % m NED, start and reference
end
