function plan = buildfile
%BUILDFILE Tasks for buildtool (issue #100, ADR-0006 D67): see tools/repo_build_plan.m.
%   Open the project first: it puts tools/ and src/ on the path.
%   buildtool -tasks     list the tasks
%   buildtool model      rebuild models/uav_first_flight.slx when it no longer matches its build script
    plan = repo_build_plan(buildplan());   % buildtool wants the word buildplan in this file
end
