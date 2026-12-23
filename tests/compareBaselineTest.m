classdef compareBaselineTest < matlab.unittest.TestCase
    % tools/compare_baseline.m (issue #99): signals against a stored baseline through Simulink.sdi.compareRuns, with one
    % absolute tolerance per signal. The first-flight baseline is recorded by tools/record_baseline.m.

    properties (Constant)
        Tolerance = struct("position_ned_m", 1e-7, "speed", 1e-3);
    end

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            for folder = ["src", "tools", "tests"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
        end
    end

    methods (Test)
        function firstFlightMatchesItsBaseline(testCase)
            % The committed model still gives the recorded first flight (needs the project open: bus types).
            [~, ~, cfg] = models.firstFlightSetup();
            testCase.addTeardown(@() modelEquivalenceTest.close());
            file = fullfile(fileparts(mfilename("fullpath")), "baselines", "first_flight.mat");
            [ok, report] = compare_baseline(first_flight_signals(sharedFlight.model(cfg)), file);
            testCase.log(1, formattedDisplayText(report));
            testCase.verifyTrue(ok);
        end

        function sameSignalsPass(testCase)
            [ok, report] = compare_baseline(testCase.signals(), testCase.baseline());
            testCase.verifyTrue(ok);
            testCase.verifyEqual(sort(report.signal), ["position_ned_m(1)"; "position_ned_m(2)"; "speed"]);
            testCase.verifyEqual(report.max_difference, zeros(3, 1));
        end

        function baselineIsReadFromItsFile(testCase)
            file = fullfile(testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture).Folder, "b.mat");
            baseline = testCase.baseline();
            save(file, "-struct", "baseline");
            testCase.verifyTrue(compare_baseline(testCase.signals(), file));
        end

        function missingTimeStampIsRejected(testCase)
            s = testCase.signals();
            s.time_s(3) = NaN;
            testCase.verifyError(@() compare_baseline(s, testCase.baseline()), "compare_baseline:signals");
        end

        function oneMicrometreInOneSampleOfOneColumnFails(testCase)
            s = testCase.signals();
            s.position_ned_m(41, 2) = s.position_ned_m(41, 2) + 1e-6;
            [ok, report] = compare_baseline(s, testCase.baseline());
            testCase.verifyFalse(ok);
            testCase.verifyEqual(report.signal(~report.pass), "position_ned_m(2)");
            testCase.verifyEqual(report.max_difference(~report.pass), 1e-6, "AbsTol", 1e-12);
        end

        function eachSignalHasItsOwnTolerance(testCase)
            % 5e-4 is inside the tolerance of speed (1e-3) and far outside the one of the position.
            s = testCase.signals();
            s.speed = s.speed + 5e-4;
            testCase.verifyTrue(compare_baseline(s, testCase.baseline()));
            s.position_ned_m = s.position_ned_m + 5e-4;
            testCase.verifyFalse(compare_baseline(s, testCase.baseline()));
        end

        function missingOrShorterSignalsAreErrors(testCase)
            s = testCase.signals();
            testCase.verifyError(@() compare_baseline(rmfield(s, "speed"), testCase.baseline()), "compare_baseline:signals");
            s.time_s = s.time_s(1:end - 1);
            s.position_ned_m = s.position_ned_m(1:end - 1, :);
            s.speed = s.speed(1:end - 1);
            testCase.verifyError(@() compare_baseline(s, testCase.baseline()), "compare_baseline:signals");
        end

        function comparisonLeavesNoRunBehind(testCase)
            before = Simulink.sdi.getRunCount();
            compare_baseline(testCase.signals(), testCase.baseline());
            testCase.verifyEqual(Simulink.sdi.getRunCount(), before);
        end
    end

    methods (Static, Access = private)
        function s = signals()
            t = (0:0.02:2)';
            s = struct("time_s", t, "position_ned_m", [sin(t), cos(t)], "speed", 700 + t);
        end

        function b = baseline()
            b = struct("signals", compareBaselineTest.signals(), "tolerance", compareBaselineTest.Tolerance);
        end
    end
end
