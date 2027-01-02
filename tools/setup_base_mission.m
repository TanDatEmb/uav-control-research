function choice = setup_base_mission(base, now)
%SETUP_BASE_MISSION What the steps of a mission are compared with (issue #416).
%   choice = setup_base_mission(base, now): both S.mission of tools/setup_state.m. base when it flies the same mission, else the file of
%   the mission of now.
    choice = base;
    if base.flight ~= now.flight, choice = struct("flight", now.flight, "own", []); end
end
