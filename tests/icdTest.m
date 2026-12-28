classdef icdTest < matlab.unittest.TestCase
    % ICD rev 2 (ADR-0004, issue #49): PX4 v1.18 names and units on the PX4 buses (D22 to D24), periods on the
    % base-step grid (ADR-0001 D6). Expected fields: tests/+px4test/expectedBuses.m (typed from the ICD doc) and
    % tests/+px4test/msgFields.m (PX4 v1.18.0 .msg files).

    properties (Constant)
        BaseStep = 0.00025;   % s, ADR-0001 D6
        % Bus objects named by PX4 message type (ADR-0004 D22); PlantState and the sensor buses are not PX4 types.
        Px4Types = ["VehicleLocalPosition", "VehicleAttitude", "VehicleAngularVelocity", "VehicleAcceleration", ...
            "TrajectorySetpoint", "VehicleAttitudeSetpoint", "VehicleRatesSetpoint", "VehicleTorqueSetpoint", ...
            "VehicleThrustSetpoint", "ActuatorMotors", "ActuatorOutputs", "ActuatorArmed", "ControlAllocatorStatus", ...
            "TakeoffStatus", "VehicleLandDetected", "BatteryStatus", "OffboardControlMode", ...
            "EscReport", "EscStatus", "HoverThrustEstimate"];
        % Rotor-group interface buses (ADR-0005 D35), not PX4 types.
        RotorGroupTypes = ["MassProperties", "RotorEnvironment", "PowerBus", "RotorWrench", "RotorTelemetry", "ExternalWrench"];
        SensorTypes = ["ImuSample", "GnssSample", "BaroSample", "MagSample"];   % renamed when sensors are built (#117)
        % SI units, "us" for timestamps, "1" for dimensionless values (range in the description), "" for
        % flags, counts, bitfields and indices (ADR-0004 D25). "-" is not a Simulink unit.
        Units = ["s", "us", "kg", "rad", "rad/s", "rad/s^2", "m/s^2", "m^2/s^4", "m", "m/s", "Pa", "T", "V", "A", "N", "N*m", "kg*m^2", "kg/m^3", "degC", "rpm", "1", ""];
        % Buses that exchange data inside the control loop: their periods divide each other.
        LoopTypes = ["VehicleAngularVelocity", "VehicleAttitude", "VehicleRatesSetpoint", "VehicleTorqueSetpoint", ...
            "ActuatorMotors", "VehicleLocalPosition", "HoverThrustEstimate"];
    end

    methods (Test)
        function theIcdHoldsExactlyTheExpectedBusObjects(testCase)
            names = string(fieldnames(icd_buses()));
            expected = [testCase.Px4Types, "PlantState", "ActuatorSaturation", testCase.RotorGroupTypes, testCase.SensorTypes];

            testCase.verifyEqual(sort(names), sort(expected(:)), "the pre-rev-2 buses are gone, none is missing");
        end

        function busFieldsMatchIcdDoc(testCase)
            buses = icd_buses();
            expected = px4test.expectedBuses();
            covered = string(fieldnames(expected));
            nonSensor = setdiff(string(fieldnames(buses)), testCase.SensorTypes');
            testCase.verifyEqual(sort(covered), sort(nonSensor), "expectedBuses lists every non-sensor bus");
            for name = reshape(string(fieldnames(expected)), 1, [])
                rows = expected.(name);
                elements = buses.(name).Elements;
                testCase.verifyEqual(string({elements.Name}), string(rows(:, 1))', name + " element names and order");
                for k = 1:size(rows, 1)
                    tag = name + "." + rows{k, 1};
                    testCase.verifyEqual(string(elements(k).DataType), string(rows{k, 2}), tag + " type");
                    testCase.verifyEqual(elements(k).Dimensions, rows{k, 3}, tag + " size");
                    testCase.verifyEqual(string(elements(k).DocUnits), string(rows{k, 4}), tag + " unit");
                end
            end
        end

        function noExtraFieldsOnPx4Buses(testCase)
            % ADR-0004 D23: a PX4-named bus is a subset of the PX4 message, in PX4 order, with PX4 array sizes.
            buses = icd_buses();
            px4 = px4test.msgFields();
            for name = testCase.Px4Types
                elements = buses.(name).Elements;
                names = string({elements.Name});
                msg = px4.(name);
                [found, where] = ismember(names, string(msg(:, 1))');
                testCase.verifyTrue(all(found), name + " has fields PX4 does not: " + strjoin(names(~found), ", "));
                testCase.verifyTrue(issorted(where, "strictascend"), name + " fields are not in PX4 order, or repeat a field");
                for k = find(found)
                    tag = name + "." + names(k);
                    testCase.verifyEqual(elements(k).Dimensions, msg{where(k), 3}, tag + " array size");
                    testCase.verifyEqual(string(elements(k).DataType), px4DataType(msg{where(k), 2}), tag + " type (ADR-0004 D24)");
                end
            end
        end

        function timestampsAreUint64MicrosecondsOnEveryPx4Bus(testCase)
            buses = icd_buses();
            for name = [testCase.Px4Types, "PlantState"]
                element = buses.(name).Elements(1);
                testCase.verifyEqual(string(element.Name), "timestamp", name);
                testCase.verifyEqual(string(element.DataType), "uint64", name);
                testCase.verifyEqual(string(element.DocUnits), "us", name);
            end
        end

        function everyUnitIsKnown(testCase)
            buses = icd_buses();
            for name = reshape(string(fieldnames(buses)), 1, [])
                units = string({buses.(name).Elements.DocUnits});
                testCase.verifyTrue(all(ismember(units, testCase.Units)), ...
                    name + " has an unknown unit: " + strjoin(setdiff(units, testCase.Units), ", "));
            end
        end

        function motorArraysHaveTwelveSlotsAndSpeedsAreRadPerSecond(testCase)
            buses = icd_buses();
            motors = buses.ActuatorMotors.Elements(string({buses.ActuatorMotors.Elements.Name}) == "control");
            testCase.verifyEqual(motors.Dimensions, 12, "PX4 NUM_CONTROLS");
            outputs = buses.ActuatorOutputs.Elements(string({buses.ActuatorOutputs.Elements.Name}) == "output");
            testCase.verifyEqual(string(outputs.DocUnits), "rad/s");
            testCase.verifyEqual(outputs.Dimensions, 16);
            names = string({buses.PlantState.Elements.Name});
            speed = buses.PlantState.Elements(names == "rotor_speed_rad_s");
            testCase.verifyEqual(string(speed.DocUnits), "rad/s");
            testCase.verifyEqual(speed.Dimensions, 12);
            testCase.verifyFalse(any(contains(names, "rpm", "IgnoreCase", true)));
        end

        function plantStateAndGroundtruthRunAtThePlantStep(testCase)
            for name = ["PlantState", testCase.RotorGroupTypes]
                testCase.verifyEqual(periodOf(name, "Ts"), testCase.BaseStep, name);
            end
            for name = ["VehicleLocalPosition", "VehicleAttitude", "VehicleAngularVelocity"]
                testCase.verifyEqual(periodOf(name, "Ts_groundtruth"), testCase.BaseStep, name + " groundtruth topic");
            end
        end

        function everyPeriodIsPositiveAndOnTheBaseStepGrid(testCase)
            for name = string(fieldnames(icd_buses()))'
                p = periodOf(name, "Ts");
                testCase.verifyGreaterThan(p, 0, name + " period must be positive");
                testCase.verifyEqual(p / testCase.BaseStep, round(p / testCase.BaseStep), ...
                    "AbsTol", 1e-9, name + " period is off the base-step grid");
            end
        end

        function sensorAndBatteryPeriodsAreTheApprovedOnes(testCase)
            % Owner decision 2026-12-22 (#117, ADR-0004 Q6): IMU 1 kHz, baro and mag 50 Hz, GNSS and battery 10 Hz.
            names = ["ImuSample", "BaroSample", "MagSample", "GnssSample", "BatteryStatus"];
            testCase.verifyEqual(arrayfun(@(n) periodOf(n, "Ts"), names), [0.001 0.02 0.02 0.1 0.1]);
        end

        function escTelemetryPeriodIsTheConfiguredOne(testCase)
            % 50 Hz, the default ESC_TELEM_RATE of ArduPilot AP_Periph; PX4 sets no rate of its own (#343).
            testCase.verifyEqual([periodOf("EscReport", "Ts"), periodOf("EscStatus", "Ts")], [0.02 0.02]);
        end

        function loopPeriodsAreIntegerMultiplesOfTheShorterOnes(testCase)
            periods = sort(arrayfun(@(n) periodOf(n, "Ts"), testCase.LoopTypes));
            for i = 1:numel(periods)
                ratio = periods(i:end) / periods(i);
                testCase.verifyEqual(ratio, round(ratio), "AbsTol", 1e-9);
            end
            testCase.verifyEqual(periodOf("VehicleAngularVelocity", "Ts"), 0.002);
            testCase.verifyEqual(periodOf("VehicleAttitude", "Ts"), 0.004);
            testCase.verifyEqual(periodOf("VehicleLocalPosition", "Ts"), 0.02);
        end

        function onlyFlagsCountsBitfieldsAndIndicesHaveNoUnit(testCase)
            % ADR-0004 D25, by type: values (double) and timestamps (uint64) have a unit, the rest has none.
            buses = icd_buses();
            for name = reshape(string(fieldnames(buses)), 1, [])
                for element = reshape(buses.(name).Elements, 1, [])
                    tag = name + "." + element.Name;
                    switch string(element.DataType)
                        case "double"
                            testCase.verifyNotEqual(string(element.DocUnits), "", tag + " is a double without a unit");
                        case "uint64"
                            testCase.verifyEqual(string(element.DocUnits), "us", tag + " is a timestamp");
                        case {"boolean", "int8", "uint8", "uint16", "uint32"}
                            testCase.verifyEqual(string(element.DocUnits), "", tag + " is a flag, count, bitfield, index or state");
                        case {"int16", "int32"}   % measured values that PX4 keeps as integers (#343)
                            testCase.verifyNotEqual(string(element.DocUnits), "", tag + " is a value without a unit");
                        case "Bus: EscReport"
                            testCase.verifyEqual(string(element.DocUnits), "", tag + " is a nested bus, its elements have the units");
                        otherwise
                            testCase.verifyFail(tag + " has the type " + element.DataType + " without a unit rule");
                    end
                end
            end
        end

        function simulinkKnowsEveryIcdUnit(testCase)
            % R2025b has no "error" value for UnitsInconsistencyMsg, so this test is the gate.
            units = distinctIcdUnits();
            testCase.assertGreaterThan(numel(units), 10, "too few units collected, the test would be vacuous");
            testCase.verifyWarningFree(@() updateModelWithUnits(testCase, units));
        end

        function simulinkRejectsADashUnit(testCase)
            % Shows that the check above sees one bad unit among the good ones.
            units = [distinctIcdUnits(), "-"];
            testCase.verifyWarning(@() updateModelWithUnits(testCase, units), "Simulink:Unit:UndefinedUnitUsageInObj");
        end

        function everyElementCarriesAFrameAndDescription(testCase)
            buses = icd_buses();
            for name = reshape(string(fieldnames(buses)), 1, [])
                elements = buses.(name).Elements;
                for k = 1:numel(elements)
                    testCase.verifyTrue(contains(string(elements(k).Description), " | "), ...
                        name + "." + elements(k).Name + " has no frame | description");
                end
            end
        end
    end
end

function units = distinctIcdUnits()
units = strings(1, 0);
buses = struct2cell(icd_buses());
for k = 1:numel(buses)
    units = [units, string({buses{k}.Elements.DocUnits})]; %#ok<AGROW>
end
units = unique(units);
end

function updateModelWithUnits(testCase, units)
% Compile a temporary model whose input is a bus with one element per unit.
elements = repmat(Simulink.BusElement, numel(units), 1);
for k = 1:numel(units)
    elements(k).Name = sprintf('element_%d', k);
    elements(k).DocUnits = char(units(k));
end
bus = Simulink.Bus;
bus.Elements = elements;
busName = "IcdUnitProbe";
assignin("base", busName, bus);
testCase.addTeardown(@() evalin("base", "clear " + busName));
model = "icd_unit_probe";
new_system(model);
testCase.addTeardown(@() close_system(model, 0));
set_param(model, "UnitsInconsistencyMsg", "warning", "SolverType", "Fixed-step", "Solver", "FixedStepDiscrete");
add_block("simulink/Sources/In1", model + "/in", "OutDataTypeStr", "Bus: " + busName, "BusOutputAsStruct", "on");
add_block("simulink/Sinks/Out1", model + "/out");
add_line(model, "in/1", "out/1");
previous = warning("on", "Simulink:Unit:UndefinedUnitUsageInObj");   % a silenced warning would pass every unit
restoreWarning = onCleanup(@() warning(previous));
set_param(model, "SimulationCommand", "update");
end

function type = px4DataType(px4Type)
% ADR-0004 D24: float32 (and float64) -> double, bool -> boolean, integers unchanged.
switch string(px4Type)
    case {"float32", "float64"}
        type = "double";
    case "bool"
        type = "boolean";
    case "EscReport"   % a nested message is a nested bus
        type = "Bus: EscReport";
    otherwise
        type = string(px4Type);
end
end

function p = periodOf(name, key)
bus = icd_buses().(name);
tokens = regexp(string(bus.Description), key + "=(\S+) s", "tokens", "once");
assert(~isempty(tokens), "icdTest:noPeriod", "%s has no '%s=<x> s' in its description", name, key);
p = str2double(tokens);
end
