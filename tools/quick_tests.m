function quick = quick_tests()
%QUICK_TESTS The quick test set that check(Mode="quick") runs (issue #352): one table row per test file.
%   quick = quick_tests() returns a table with the columns
%     file    test file, "tests/fooTest.m"
%     module  the package of src/ the file tests ("ctrl" for src/+ctrl); the file names it as "ctrl." in its code
%   The set holds the fast unit tests of every module of src/, and no test that builds or runs the model, generates
%   code, compares wall clocks or opens windows. tests/quickSetTest.m checks that every module of src/ has a file here,
%   that every file exists and that it names its module. Adding a test here changes only how long the quick run takes;
%   the full check still runs every test.
    rows = [
        "aeroBodyDragTest",                    "aero"
        "allocTest",                           "alloc"
        "allocAirmodeTest",                    "alloc"
        "ctrlAttitudeTest",                    "ctrl"
        "ctrlGotoTest",                        "ctrl"
        "ctrlHoverThrustTest",                 "ctrl"
        "ctrlLandDetectorTest",                "ctrl"
        "ctrlMissionTest",                     "ctrl"
        "ctrlPositionTest",                    "ctrl"
        "ctrlRateTest",                        "ctrl"
        "ctrlSequencerTest",                   "ctrl"
        "ctrlTakeoffTest",                     "ctrl"
        "envAtmosphereTest",                   "env"
        "envWindTest",                         "env"
        "envWindPresetTest",                   "env"
        "estimatorTruthTest",                  "estimator"
        "evalAssessmentsTest",                 "eval"
        "evalMetricsTest",                     "eval"
        "evalMissionMetricsTest",              "eval"
        "framesTest",                          "frames"
        "framesEulerTest",                     "frames"
        "framesQuatHelpersTest",               "frames"
        "modelScheduleTest",                   "models"
        "plantRigidBodyTest",                  "plant"
        "powerBatteryTest",                    "power"
        "propulsionBemtTest",                  "propulsion"
        "propulsionEscStatusTest",             "propulsion"
        "propulsionGroundEffectTest",          "propulsion"
        "propulsionImbalanceTest",             "propulsion"
        "propulsionMotorTest",                 "propulsion"
        "propulsionMotorEscL1Test",            "propulsion"
        "propulsionPropellerL1Test",           "propulsion"
        "propulsionPropellerTableTest",        "propulsion"
        "propulsionRotorTest",                 "propulsion"
        "timeHelpersTest",                     "util"
        "vizTest",                             "viz"
        ];
    quick = table("tests/" + rows(:, 1) + ".m", rows(:, 2), 'VariableNames', {'file', 'module'});
end
