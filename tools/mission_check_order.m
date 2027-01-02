function mission_check_order(steps)
%MISSION_CHECK_ORDER A flight starts with a takeoff and ends with a landing or in the air (issue #416).
%   mission_check_order(steps): plan.steps of tools/mission_plan.m. The first step is a takeoff and no other one is. Nothing follows
%   a landing, not even a takeoff: ctrl.missionSetpoint disarms COM_DISARM_LAND after it and arms once per flight.
%   Error id: mission:order, with a text for the user.
    if isempty(steps), error("mission:order", "A mission starts with Takeoff."); end
    kinds = [steps.kind];
    if kinds(1) ~= "takeoff", error("mission:order", "The first step must be Takeoff."); end
    if any(kinds(2:end) == "takeoff"), error("mission:order", "Takeoff can only be the first step."); end
    if any(kinds(1:end - 1) == "land")
        error("mission:order", "Land must be the last step: the motors stop after it and do not start again in the same flight.");
    end
end
