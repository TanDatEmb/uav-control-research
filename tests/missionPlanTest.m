classdef missionPlanTest < matlab.unittest.TestCase
%MISSIONPLANTEST A mission to the steps of the Mission page and back (issue #416).
    properties (TestParameter)
        name = cellstr(mission_names())
    end
    methods (TestClassSetup)
        function paths(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, "config"), "IncludingSubfolders", true));
        end
    end
    methods (Test)
        function everyFileComesBackBitForBit(testCase, name)
            mission = feval(name);
            plan = mission_plan(mission);
            testCase.verifyTrue(isequaln(mission_from_plan(mission, plan), mission));
            testCase.verifyFalse(plan.wind.kept);
            testCase.verifyEqual(plan.steps(1).kind, "takeoff");
            testCase.verifyFalse(any([plan.steps(2:end).kind] == "takeoff"));
            plan.steps(1).duration_s = plan.steps(1).duration_s + 1;   % later steps move along and keep their setpoints
            longer = mission_from_plan(mission, plan);
            testCase.verifyEqual([longer.segments(2:end).start_s], [mission.segments(2:end).start_s] + 1, "AbsTol", 1e-9);
            testCase.verifyTrue(isequaln(rmfield(longer.segments, "start_s"), rmfield(mission.segments, "start_s")));
        end

        function eachKindGivesItsSetpoint(testCase)
            base = mission_turns();
            plan = mission_plan(base);
            s = plan.steps(1); up = s; s.from = 0; s.kind = "goto"; s.north_m = 2; s.east_m = 3; s.height_m = 4; s.nose_deg = 90; s.smooth = true;
            v = s; v.kind = "speed"; v.smooth = false; v.north_m_s = 1; v.east_m_s = -2;
            t = s; t.kind = "tilt"; t.smooth = false; t.roll_deg = 10; t.pitch_deg = -5; t.thrust = 0.6;
            l = s; l.kind = "land"; l.smooth = false; l.sink_m_s = 0.7;
            plan.steps = [up s v t l];
            g = mission_from_plan(base, plan).segments;
            testCase.verifyEqual(g(1).position_m, [0; 0; -3]);
            g = g(2:end);
            testCase.verifyEqual(g(1).position_m, [2; 3; -4]);
            testCase.verifyTrue(g(1).shaped);
            testCase.verifyEqual(g(1).yaw_rad, pi / 2, "AbsTol", 1e-12);
            testCase.verifyEqual(g(2).position_m, [NaN; NaN; -4]);
            testCase.verifyEqual(g(2).velocity_m_s, [1; -2; NaN]);
            testCase.verifyEqual(g(3).attitude_rad, [10; -5; 0] * pi / 180, "AbsTol", 1e-12);
            testCase.verifyEqual(g(3).thrust, 0.6);
            testCase.verifyEqual(g(4).velocity_m_s, [NaN; NaN; 0.7]);
            back = mission_plan(mission_from_plan(base, plan)).steps;
            testCase.verifyEqual([back.kind], ["takeoff" "goto" "speed" "tilt" "land"]);
        end

        function aStepThatCannotBeEditedIsKept(testCase)
            base = mission_step_responses();
            plan = mission_plan(base);
            kept = find([plan.steps.kind] == "kept", 1);
            testCase.assertNotEmpty(kept);
            order = [1, kept, setdiff(2:numel(plan.steps), kept)];
            plan.steps = plan.steps(order);
            g = mission_from_plan(base, plan).segments;
            testCase.verifyTrue(isequaln(rmfield(g(2), "start_s"), rmfield(base.segments(kept), "start_s")));
        end

        function windSetsWhatItNeeds(testCase)
            base = mission_turns();
            plan = mission_plan(base);
            testCase.verifyFalse(plan.wind.on);
            plan.wind.on = true; plan.wind.gust = true; plan.wind.gust_start_s = 12; plan.wind.gust_hold_m = -1;
            windy = mission_from_plan(base, plan);
            testCase.verifyEqual(windy.environment.wind_ned_m_s, [0; 6.7; 0], "AbsTol", 1e-9);
            testCase.verifyEqual(windy.environment.gust_hold_m, Inf);
            testCase.verifyEqual(windy.levels.propeller, propulsion.PropellerModel.gzFull);
            testCase.verifyEqual(windy.levels.wind, env.WindModel.dryden);
            again = mission_plan(windy);
            testCase.verifyEqual(again.wind, plan.wind);
            calm = plan; calm.wind.beaufort = 0; calm.wind.turbulence = "none"; calm.wind.gust = false; calm.wind.gust_hold_m = 60; calm.wind.gust_start_s = 0;
            testCase.verifyEqual(mission_plan(mission_from_plan(base, calm)).wind, setfield(calm.wind, "turbulence", "none"), "force 0 is 0.1 m/s and still a wind");
            again.wind = mission_plan(base).wind;
            testCase.verifyTrue(isequaln(mission_from_plan(windy, again), base), "without wind it is the mission from before");
        end

        function takeoffFirstAndNothingAfterLand(testCase)
            base = mission_turns();   % takeoff, turn, turn, land
            good = mission_plan(base);
            for order = {[2 1 3 4], [2 3 4], [1 2 4 3], [1 1 2 4], [1 2 3 4 4], [1 2 3 4 1]}
                bad = good;
                bad.steps = good.steps(order{1});
                testCase.verifyError(@() mission_from_plan(base, bad), "mission:order", mat2str(order{1}));
            end
            testCase.verifyError(@() mission_from_plan(base, setfield(good, "steps", {1}, "from", 9)), "mission:plan");
            good.steps = good.steps([1 3 2]);   % may end in the air
            testCase.verifyEqual(numel(mission_from_plan(base, good).segments), 3);
        end

        function aWrongValueSaysWhy(testCase)
            base = mission_turns();
            good = mission_plan(base);
            bad = good; bad.steps(2).duration_s = 1.013; testCase.verifyError(@() mission_from_plan(base, bad), "mission:plan");
            bad = good; bad.steps(2).kind = "tilt"; bad.steps(2).thrust = 0; testCase.verifyError(@() mission_from_plan(base, bad), "mission:plan");
            bad = good; bad.steps(2).height_m = 0; testCase.verifyError(@() mission_from_plan(base, bad), "mission:plan");
            bad = good; bad.steps(2).north_m = NaN; testCase.verifyError(@() mission_from_plan(base, bad), "mission:plan");
            bad = good; bad.wind.on = true; bad.wind.gust = true; bad.wind.turbulence = "none"; testCase.verifyError(@() mission_from_plan(base, bad), "mission:plan");
        end
    end
end
