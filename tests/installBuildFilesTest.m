classdef installBuildFilesTest < matlab.unittest.TestCase
    % tools/install_build_files.m with a made-up pack (issue #380). No model is built.
    properties
        Cache
        Pack
    end

    methods (TestMethodSetup)
        function folders(testCase)
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(fileparts(fileparts(mfilename("fullpath"))), "tools")));
            testCase.Cache = string(testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture).Folder);
            testCase.Pack = string(testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture).Folder);
            before = Simulink.fileGenControl("getConfig");
            testCase.addTeardown(@() Simulink.fileGenControl("setConfig", "config", before));
            Simulink.fileGenControl("set", "CacheFolder", testCase.Cache, "CodeGenFolder", testCase.Cache);
        end
    end

    methods
        function file = pack(testCase, release, system)
            from = fullfile(testCase.Pack, "from"); mkdir(fullfile(from, "slprj", "_jitprj"));
            writelines("new", fullfile(from, "slprj", "_jitprj", "a.l"));
            writelines("new", fullfile(from, "slprj", "_jitprj", "b.l"));
            if nargin > 1
                writelines(jsonencode(struct("release", release, "computer", system, "commit", "0")), fullfile(from, "build_files.json"));
            end
            file = fullfile(testCase.Pack, "pack.zip");
            zip(file, "*", from);
        end
    end

    methods (Test)
        function onlyMissingFilesAreAdded(testCase)
            mkdir(fullfile(testCase.Cache, "slprj", "_jitprj"));
            own = fullfile(testCase.Cache, "slprj", "_jitprj", "a.l");
            writelines("own", own);
            file = testCase.pack(version("-release"), computer);
            testCase.verifyEqual(install_build_files(file), 1);
            testCase.verifyEqual(strip(string(fileread(own))), "own");
            testCase.verifyTrue(isfile(fullfile(testCase.Cache, "slprj", "_jitprj", "b.l")));
            testCase.verifyFalse(isfile(fullfile(testCase.Cache, "build_files.json")));
            testCase.verifyEqual(install_build_files(file), 0, "a second install adds nothing");
        end

        function aPackOfAnotherMatlabIsRejected(testCase)
            testCase.verifyError(@() install_build_files(testCase.pack("0000a", computer)), "install_build_files:otherMatlab");
            testCase.verifyFalse(isfolder(fullfile(testCase.Cache, "slprj")));
        end

        function aPackOfAnotherSystemIsRejected(testCase)
            testCase.verifyError(@() install_build_files(testCase.pack(version("-release"), "OTHER")), "install_build_files:otherMatlab");
        end

        function theProjectMustBeOpen(testCase)
            file = testCase.pack(version("-release"), computer);
            testCase.applyFixture(matlab.unittest.fixtures.CurrentFolderFixture(testCase.Cache));
            testCase.verifyError(@() install_build_files(file), "install_build_files:noCache");
        end

        function anyOtherZipIsRejected(testCase)
            testCase.verifyError(@() install_build_files(testCase.pack()), "install_build_files:notAPack");
        end
    end
end
