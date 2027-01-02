function mission = setup_mission(choice)
%SETUP_MISSION The mission struct of a choice of the window Flight setup (issue #416).
%   mission = setup_mission(choice): choice is S.mission of tools/setup_state.m. The changed mission choice.own, else the file of the
%   mission choice.flight (tools/mission_config.m), else [] for a flight without steps (config/scenario/first_flight_cases.m).
    mission = choice.own;
    if isempty(mission) && any(choice.flight == mission_names()), mission = feval(choice.flight); end
end
