classdef runLoopGoldenTest < matlab.unittest.TestCase
    % Golden logs of tools/run_loop.m (issue #56, item 0), first recorded on d4ba68c, re-recorded for #94
    % (ctrl.vecNorm replaces norm, which changes the last bits by design; MATLAB R2025b, glnxa64):
    % the first-flight scenario (45 s) and the same scenario for 2 s with a constant nonzero ExternalWrench. The logs are
    % too large for the repo (about 70 MB each; .mat files are also forbidden outside tests/baselines), so the fixture
    % holds a SHA-256 digest of every log field (class, size and raw bytes) plus its first and last row. Equal digests
    % mean bit-identical logs: 0 tolerance. The digests are of this machine's MATLAB (R2025b, glnxa64); another CPU or
    % release may round differently and then needs a new recording from the same commit.

    properties (Constant)
        Fixture = fullfile(fileparts(mfilename("fullpath")), "fixtures", "run_loop_golden.json");
    end

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            for folder = ["src", "tools", "config", "config/vehicle", "config/alloc", "config/ctrl", "config/estimator", ...
                    "config/profiles", "config/env", "config/power"]
                if isfolder(fullfile(root, folder))
                    testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
                end
            end
        end
    end

    methods (Test)
        function firstFlightIsBitIdentical(testCase)
            golden = runLoopGoldenTest.load();
            testCase.verifyEqual(runLoopGoldenTest.digests(sharedFlight.loop(runLoopGoldenTest.firstFlight())), golden.first_flight);
        end

        function externalWrenchIsBitIdentical(testCase)
            golden = runLoopGoldenTest.load();
            testCase.verifyEqual(runLoopGoldenTest.digests(run_loop(runLoopGoldenTest.externalWrench())), ...
                golden.external_wrench);
        end
    end

    methods (Static)
        function cfg = firstFlight()
            % The cfg of tests/loopFirstFlightTest.m.
            sc = scenario_first_flight().scenario_first_flight;
            x0 = plant.groundRestState(rigid_body_params().rigid_body_params, ground_contact_params().ground_contact_params);
            cfg = struct("duration_s", sc.duration_s, "profile", "x500_corrected", "initial_state", x0, ...
                "thrust_sp", zeros(3, 1), "attitude_control", true, "position_control", true, "flight_sequence", sc);
        end

        function cfg = externalWrench()
            % First flight for 2 s (arm 0.5 s, rotor rampup from 1.5 s) with a constant wrench: lift, side force, torque.
            cfg = runLoopGoldenTest.firstFlight();
            cfg.duration_s = 2;
            cfg.external_wrench = struct("force_frd_n", [0.6; -0.4; -3], "torque_frd_nm", [0.02; -0.01; 0.005]);
        end

        function d = digests(log)
            % One entry per log field, in field order: class, size, SHA-256 of the raw bytes, first and last row.
            names = string(fieldnames(log));
            d = struct();
            for name = names'
                v = log.(name);
                md = java.security.MessageDigest.getInstance("SHA-256");
                raw = reshape(v, [], 1);
                if islogical(raw), raw = uint8(raw); end
                md.update(typecast(raw, "uint8"));
                hash = lower(reshape(dec2hex(typecast(md.digest(), "uint8"), 2)', 1, []));
                d.(name) = struct("class", class(v), "size", size(v), "sha256", hash, ...
                    "first", sprintf('%.17g ', double(v(1, :))), "last", sprintf('%.17g ', double(v(end, :))));
            end
        end

        function record()
            % Writes the fixture. Run only for a change that alters run_loop's arithmetic by design (last: #94).
            golden = struct("first_flight", runLoopGoldenTest.digests(run_loop(runLoopGoldenTest.firstFlight())), ...
                "external_wrench", runLoopGoldenTest.digests(run_loop(runLoopGoldenTest.externalWrench())));
            fid = fopen(runLoopGoldenTest.Fixture, "w");
            closer = onCleanup(@() fclose(fid));
            fprintf(fid, "%s\n", jsonencode(golden, "PrettyPrint", true));
        end

        function golden = load()
            golden = jsondecode(fileread(runLoopGoldenTest.Fixture));
            for run = ["first_flight", "external_wrench"]
                for name = string(fieldnames(golden.(run)))'
                    e = golden.(run).(name);
                    e.size = reshape(e.size, 1, []);   % jsondecode returns a column
                    golden.(run).(name) = e;
                end
            end
        end
    end
end
