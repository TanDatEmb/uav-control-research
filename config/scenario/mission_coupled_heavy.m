function mission = mission_coupled_heavy()
%MISSION_COUPLED_HEAVY config/scenario/mission_coupled.m with 20 % more mass and inertia than the controller assumes (issue #371).
%   mission = mission_coupled_heavy(): the same commands, so the difference to mission_coupled is the effect of the error.
%   Thrust over weight falls from 1.69 to 1.41.
    mission = mission_coupled();
    mission.mass_factor = 1.2;
    mission.inertia_factor = 1.2;
end
