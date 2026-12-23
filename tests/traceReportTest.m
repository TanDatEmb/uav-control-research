classdef traceReportTest < matlab.unittest.TestCase
    % docs/requirements.csv and tools/trace_report.m (issue #99, ADR-0006 D62): requirement IDs, their tests by TestTags.

    properties
        Root
    end

    methods (TestClassSetup)
        function addFolders(testCase)
            testCase.Root = string(fileparts(fileparts(mfilename("fullpath"))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(testCase.Root, "tools")));
        end
    end

    methods (Test)
        function everyFirstFlightRequirementHasATest(testCase)
            [report, text] = trace_report();
            testCase.verifyEqual(report.id', compose("FF-%02d", [1:9, 11:31]), "no gap or repeat but FF-10 (dropped, #207)");
            testCase.verifyEmpty(report.id(~report.tested), "every requirement has a tagged test");
            for id = report.id'
                testCase.verifySubstring(text, id);
            end
        end

        function untestedAndUnknownIdsAreFlagged(testCase)
            % One requirement with two tests, one with none, one tag without a requirement; other tags are ignored.
            [csv, folder] = testCase.project(["FF-01,rise", "FF-02,settle"], ...
                ["methods (Test, TestTags = {'FF-01'})", "function a(~), end", "function b(~), end", "end", ...
                "methods (Test, TestTags = {'Slow', 'FF-77'})", "function c(~), end", "end"]);
            [report, text] = trace_report(csv, folder);
            testCase.verifyEqual(report.id, ["FF-01"; "FF-02"; "FF-77"]);
            testCase.verifyEqual(report.tested, [true; false; true]);
            testCase.verifyEqual(report.known, [true; true; false]);
            testCase.verifyEqual(report.tests(1), "traceSampleTest/a, traceSampleTest/b");
            testCase.verifySubstring(text, "FF-02  NOT TESTED");
            testCase.verifySubstring(text, "FF-77  NOT IN THE CSV");
        end

        function repeatedIdIsAnError(testCase)
            [csv, folder] = testCase.project(["FF-01,rise", "FF-01,settle"], ["methods (Test)", "function a(~), end", "end"]);
            testCase.verifyError(@() trace_report(csv, folder), "trace_report:id");
        end

        function requirementRowsAreComplete(testCase)
            r = readtable(fullfile(testCase.Root, "docs", "requirements.csv"), "TextType", "string", "Delimiter", ",");
            testCase.verifyEqual(string(r.Properties.VariableNames), ["id", "cases", "metric", "side", "limit", "unit", "text", "source"]);
            testCase.verifyTrue(all(ismember(r.side, ["max", "min", "below"])));
            testCase.verifyTrue(isnumeric(r.limit) && all(isfinite(r.limit)));
            testCase.verifyFalse(any(ismissing(r), "all"));
        end
    end

    methods (Access = private)
        function [csv, folder] = project(testCase, rows, body)
            folder = string(testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture).Folder);
            csv = fullfile(folder, "requirements.csv");
            writelines(["id,text", rows], csv);
            folder = fullfile(folder, "sample");
            mkdir(folder);
            writelines(["classdef traceSampleTest < matlab.unittest.TestCase", body, "end"], fullfile(folder, "traceSampleTest.m"));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(folder));
        end
    end
end
