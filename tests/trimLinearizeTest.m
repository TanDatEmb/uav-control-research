classdef trimLinearizeTest < matlab.unittest.TestCase
    % Hover trim and linearization (issue #103): tools/trim_hover.m, tools/linearize_hover.m.
    % Hand model at level hover with N equal rotors, T = k_F w^2 = m g / N each, hub i at r_i = [xi; yi; zi] (FRD):
    %   dv/dq_wb: R(q) [0; 0; -N T] / m gives dvx/dqy = -2 g, dvy/dqx = +2 g (R13 = 2 (xz + wy), R23 = 2 (yz - wx))
    %   dvz/dw_i = -2 k_F w / m;  [dp; dq; dr]/dw_i = [-yi 2 k_F w / Ixx; xi 2 k_F w / Iyy; s_i 2 k_Q w / Izz]
    %   rotor lag: dw_i' = (u_i - w_i) / tau, tau = tau_up or tau_down by the sign of u_i - w_i. At trim the slope jumps,
    %   and a central difference gives the mean (1 / tau_up + 1 / tau_down) / 2.
    % State x = [pos_ned_m; vel_ned_m_s; q_wb; rates_rad_s; rotor speeds rad/s], input u = rotor speed commands rad/s.

    properties (Constant)
        RelTol = 1e-6;
    end

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            for folder = ["src", "tools", "config/vehicle"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
        end
    end

    methods (Test)
        function trimSpeedMatchesTheWeight(testCase)
            [vehicle, rotor, pp] = trimLinearizeTest.params();
            trim = trim_hover(struct());
            n = numel(rotor);
            omega = sqrt(vehicle.mass_kg * vehicle.gravity_m_s2 / (n * pp.motor_thrust_coeff_n_s2));
            testCase.verifySize(trim.rotor_speed_rad_s, [n 1]);
            testCase.verifyEqual(trim.rotor_speed_rad_s, omega * ones(n, 1), "RelTol", 1e-9);
            testCase.verifyLessThanOrEqual(trim.residual_norm, 1e-9);
            testCase.verifyEqual(trim.x([1 2 4:13]), [zeros(5, 1); 1; zeros(6, 1)], "level, at rest");
        end

        function residualIsZeroOnTheIndependentWrench(testCase)
            % The residual recomputed with plant.quadXWrench, a path trim_hover does not use.
            vehicle = trimLinearizeTest.params();
            trim = trim_hover(struct());
            [force, torque] = plant.quadXWrench(vehicle.motor_thrust_coeff_n_s2 * trim.rotor_speed_rad_s .^ 2, vehicle);
            dx = plant.rigidBodyDerivative(trim.x, force, torque, vehicle);
            testCase.verifyLessThanOrEqual(norm(dx), 1e-9);
        end

        function trimFollowsMassAndRotorScale(testCase)
            % +10 % mass; all rotors at 0.9 thrust: w = sqrt(m g / (n 0.9 k_F)).
            [vehicle, rotor, pp] = trimLinearizeTest.params();
            vehicle.mass_kg = 1.1 * vehicle.mass_kg;
            [rotor.thrust_scale] = deal(0.9);
            trim = trim_hover(struct("vehicle", vehicle, "rotor", rotor));
            omega = sqrt(vehicle.mass_kg * vehicle.gravity_m_s2 / (4 * 0.9 * pp.motor_thrust_coeff_n_s2));
            testCase.verifyEqual(trim.rotor_speed_rad_s, omega * ones(4, 1), "RelTol", 1e-9);
        end

        function trimSolvesUnequalRotors(testCase)
            % Rotor 1 at 0.8 thrust and 0.8 torque: same T_i as before, so w_1 = w / sqrt(0.8), the others unchanged.
            [vehicle, rotor, pp] = trimLinearizeTest.params();
            rotor(1).thrust_scale = 0.8;
            rotor(1).torque_scale = 0.8;
            trim = trim_hover(struct("rotor", rotor));
            omega = sqrt(vehicle.mass_kg * vehicle.gravity_m_s2 / (4 * pp.motor_thrust_coeff_n_s2));
            testCase.verifyEqual(trim.rotor_speed_rad_s, omega * [1 / sqrt(0.8); 1; 1; 1], "RelTol", 1e-9);
            testCase.verifyLessThanOrEqual(trim.residual_norm, 1e-9);
        end

        function noLevelHoverRaises(testCase)
            [vehicle, rotor] = trimLinearizeTest.params();
            heavy = vehicle;
            heavy.mass_kg = 4 * vehicle.mass_kg;   % needs 81 N, the four rotors give 34 N
            testCase.verifyError(@() trim_hover(struct("vehicle", heavy)), "trim:noSolution");
            rotor(1).thrust_scale = 0;             % three rotors cannot hold a level hover
            testCase.verifyError(@() trim_hover(struct("rotor", rotor)), "trim:noSolution");
            rotor(1).thrust_scale = 1;
            rotor(1).omega_max_scale = 0;          % a rotor that cannot turn
            testCase.verifyError(@() trim_hover(struct("rotor", rotor)), "trim:noSolution");
        end

        function badConfigRaises(testCase)
            testCase.verifyError(@() trim_hover(3), "trim:config");
            testCase.verifyError(@() trim_hover(struct("vehicel", 1)), "trim:config");
            testCase.verifyError(@() linearize_hover(struct("vehicel", 1)), "trim:config");
            testCase.verifyError(@() trim_hover(struct("vehicle", 1)), "trim:config");
            testCase.verifyError(@() trim_hover(struct("rotor", [])), "trim:config");
            testCase.verifyError(@() trim_hover(struct("propulsion", struct("SIM_GZ_EC_MAX", 0))), "trim:config");
        end

        function linearizationMatchesTheHandModel(testCase)
            [vehicle, rotor, pp] = trimLinearizeTest.params();
            [A, B, trim] = linearize_hover(struct());
            testCase.verifySize(A, [17 17]);
            testCase.verifySize(B, [17 4]);
            testCase.verifyHandModel(A, B, vehicle, rotor, pp, trim.rotor_speed_rad_s);
        end

        function sixScaledRotorsMatchTheHandModel(testCase)
            % N = 6 on a 0.25 m circle, alternating spin, rotor 3 four times slower, all at 0.9 thrust and 0.8 torque.
            [vehicle, rotor, pp] = trimLinearizeTest.params();
            rotor = repmat(rotor(1), 1, 6);
            angles = (0:5) * pi / 3 + pi / 6;
            for i = 1:6
                rotor(i).position_frd_m = [0.25 * cos(angles(i)); 0.25 * sin(angles(i)); -0.06];
                rotor(i).spin_dir = (-1)^i;
                rotor(i).thrust_scale = 0.9;
                rotor(i).torque_scale = 0.8;
            end
            rotor(3).time_constant_scale = 4;
            [A, B, trim] = linearize_hover(struct("rotor", rotor));
            testCase.verifySize(A, [19 19]);
            testCase.verifySize(B, [19 6]);
            omega = sqrt(vehicle.mass_kg * vehicle.gravity_m_s2 / (6 * 0.9 * pp.motor_thrust_coeff_n_s2));
            testCase.verifyEqual(trim.rotor_speed_rad_s, omega * ones(6, 1), "RelTol", 1e-9);
            testCase.verifyHandModel(A, B, vehicle, rotor, pp, trim.rotor_speed_rad_s);
        end

        function rotorHeldOffHasZeroRowsAndColumns(testCase)
            % A disabled fifth rotor in slot 1 (omega_max_scale 0) next to the four that hover (Codex, PR 110).
            [vehicle, rotor, pp] = trimLinearizeTest.params();
            five = rotor([1 1:4]);
            five(1).omega_max_scale = 0;
            [A, B, trim] = linearize_hover(struct("rotor", five));
            testCase.verifyEqual(trim.rotor_speed_rad_s(1), 0);
            testCase.verifyEqual(A(14, :), zeros(1, 18));
            testCase.verifyEqual(A(:, 14), zeros(18, 1));
            testCase.verifyEqual([B(14, :)'; B(:, 1)], zeros(23, 1));
            keep = [1:13, 15:18];
            testCase.verifyHandModel(A(keep, keep), B(keep, 2:5), vehicle, rotor, pp, trim.rotor_speed_rad_s(2:5));
        end

        function lagPredictsTheRotorStep(testCase)
            % Equal time constants (no kink): A and B rows 14 to 17 give the exact lag (u - w) / tau of a held command,
            % checked with propulsion.motorStep over dt = 0.25 ms: w + (1 - exp(-dt / tau)) (u - w).
            [vehicle, ~, pp] = trimLinearizeTest.params();
            pp.time_constant_down_s = pp.time_constant_up_s;
            [A, B, trim] = linearize_hover(struct("propulsion", pp));
            tau = pp.time_constant_up_s;
            dt = 0.00025;
            w0 = trim.rotor_speed_rad_s;
            dw = [5; -8; 3; -2];
            du = [-10; 4; 7; 6];
            pMotor = struct("time_constant_up_s", tau, "time_constant_down_s", tau, "SIM_GZ_EC_MAX", pp.SIM_GZ_EC_MAX, ...
                "motor_thrust_coeff_n_s2", vehicle.motor_thrust_coeff_n_s2);
            next = propulsion.motorStep(w0 + du, struct("omega_rad_s", w0 + dw), pMotor, dt);
            rate = A(14:17, 14:17) * dw + B(14:17, :) * du;
            testCase.verifyEqual(w0 + dw + tau * (1 - exp(-dt / tau)) * rate, next, "AbsTol", 1e-6);
        end

        function linearizationPredictsASmallStep(testCase)
            % Rows 1 to 13 of A (B is zero there) against the nonlinear derivative built from another wrench function
            % (plant.quadXWrench), all states perturbed together: the error is second order. Rows 14 to 17: see
            % lagPredictsTheRotorStep.
            vehicle = trimLinearizeTest.params();
            [A, ~, trim] = linearize_hover(struct());
            % position, velocity, q (tangent to the unit quaternion at [1; 0; 0; 0]), rates, rotor speeds (rad/s)
            dirX = [0.3; -0.7; 0.5; 0.9; -0.4; 0.6; 0; 0.8; -0.5; 0.7; -0.6; 0.4; 0.9; 70; -40; 55; -85];
            x0 = [trim.x; trim.rotor_speed_rad_s];
            err = zeros(1, 2);
            eps0 = [1e-3 5e-4];
            for k = 1:2
                x = x0 + eps0(k) * dirX;
                [force, torque] = plant.quadXWrench(vehicle.motor_thrust_coeff_n_s2 * x(14:17) .^ 2, vehicle);
                dx = plant.rigidBodyDerivative(x(1:13), force, torque, vehicle);
                err(k) = norm(dx - A(1:13, :) * (eps0(k) * dirX));
            end
            testCase.verifyEqual(err(1) / err(2), 4, "RelTol", 0.01);
        end

        function sameConfigGivesIdenticalMatrices(testCase)
            [A1, B1] = linearize_hover(struct());
            [A2, B2] = linearize_hover(struct());
            testCase.verifyTrue(isequal(A1, A2) && isequal(B1, B2));
        end

        function callerPathIsRestored(testCase)
            before = path;
            linearize_hover(struct());
            testCase.verifyEqual(path, before);
        end

        function noToolboxCallOutsideDev(testCase)
            % Criterion 5: no file under src/, tests/ or tools/ outside tools/dev calls a UAV Toolbox, Aerospace or
            % Simulink Control Design function or library.
            root = string(fileparts(fileparts(mfilename("fullpath"))));
            hits = strings(0, 1);
            nFiles = 0;
            for top = ["src", "tests", "tools"]
                files = dir(fullfile(root, top, "**", "*.m"));
                for k = 1:numel(files)
                    file = string(fullfile(files(k).folder, files(k).name));
                    if startsWith(file, fullfile(root, "tools", "dev") + filesep)
                        continue
                    end
                    nFiles = nFiles + 1;
                    hits = [hits; file + ": " + trimLinearizeTest.toolboxCalls(fileread(file))]; %#ok<AGROW>
                end
            end
            testCase.verifyGreaterThan(nFiles, 80);
            testCase.verifyEmpty(hits, strjoin(hits, newline));
        end

        function toolboxScanFindsCalls(testCase)
            % the names are joined to "(" at run time, so this file has no hit itself
            bad = ["q = quatmultiply" + "(a, b);", "sys = linearize" + "(mdl, io);", "f = @" + "atmosisa;", ...
                "s = uav" + "Scenario();", "add_block(""aero" + "lib6dof2/x"", p);", "x = sprintf(""%d"", findop" + "(m));", ...
                "s = uav" + "Scenario;", "o = linearize" + "Options;", "add_block(""slctrl" + "blks/x"", p);"];
            good = ["[A, B] = linearize_hover(cfg);", "q = frames.quatMultiply(a, b);", "    % linearize" + "(mdl) in a comment", ...
                "s.airspeed = 3;"];
            for text = bad
                testCase.verifyNumElements(trimLinearizeTest.toolboxCalls(text), 1, text);
            end
            for text = good
                testCase.verifyEmpty(trimLinearizeTest.toolboxCalls(text), text);
            end
        end
    end

    methods (Test)
        function groundEffectAndVortexRingLeaveTheHoverModel(testCase)
            % The trim is 10 m above the ground: the ground effect is exactly 1 from 1.1 m up, the vortex ring is only a flag.
            [~, ~, pp] = trimLinearizeTest.params();
            [A, B, trim] = linearize_hover(struct("propulsion", pp));
            pp.ground_effect = true;
            pp.vortex_ring = true;
            [A1, B1, trim1] = linearize_hover(struct("propulsion", pp));
            testCase.verifyEqual({A1, B1, trim1.rotor_speed_rad_s}, {A, B, trim.rotor_speed_rad_s});
        end

        function tiltedMotorsTrimWhenTheSideForceCancels(testCase)
            % Issue #359. 3/3/3/3 deg: equal speeds, higher by 1 / sqrt(cos 3 deg). 0/0/3/3 deg: the heading needs
            % T_01 c = T_23 (r sin 3 + c cos 3), the side forces of a diagonal pair cancel. 3/2/3/1 deg pushes sideways in a
            % level attitude, so there is no level hover.
            [vehicle, rotor] = trimLinearizeTest.params();
            upright = trim_hover(struct()).rotor_speed_rad_s;
            tilt = @(angles) trimLinearizeTest.tiltedRotors(rotor, angles);
            trim = trim_hover(struct("rotor", tilt(3)));
            testCase.verifyEqual(trim.rotor_speed_rad_s, upright / sqrt(cosd(3)), "RelTol", 1e-9);
            trim = trim_hover(struct("rotor", tilt([0 0 3 3])));
            thrust = trim.rotor_speed_rad_s .^ 2;
            lever = norm(vehicle.motor_pos_frd_m(1:2, 1)) * sind(3) + vehicle.yaw_torque_per_thrust_m * cosd(3);
            testCase.verifyEqual(thrust([1 2]) ./ thrust([3 4]), lever / vehicle.yaw_torque_per_thrust_m * [1; 1], "RelTol", 1e-9);
            testCase.verifyError(@() trim_hover(struct("rotor", tilt([3 2 3 1]))), "trim:noSolution");
        end

        function tiltedMotorsRaiseTheYawEffectiveness(testCase)
            % 3 deg on every rotor: yaw acceleration per speed command grows by (r sin 3 + c cos 3) / c at the higher trim speed.
            [vehicle, rotor] = trimLinearizeTest.params();
            [A0, ~, trim0] = linearize_hover(struct());
            [A, ~, trim] = linearize_hover(struct("rotor", trimLinearizeTest.tiltedRotors(rotor, 3)));
            c = vehicle.yaw_torque_per_thrust_m;
            gain = (norm(vehicle.motor_pos_frd_m(1:2, 1)) * sind(3) + c * cosd(3)) / c;
            testCase.verifyEqual(A(13, 14:17), A0(13, 14:17) * gain * trim.rotor_speed_rad_s(1) / trim0.rotor_speed_rad_s(1), "RelTol", testCase.RelTol);
        end

        function rotorMomentumAddsTheAccelerationTorque(testCase)
            % rotor_body momentum (#87): dr/dt gains spin_dir J_r / I_zz times d(speed)/dt, in A and in B; the rest stays.
            [vehicle, rotor, pp] = trimLinearizeTest.params();
            [A0, B0] = linearize_hover(struct());
            pp.level.rotor_body = propulsion.RotorBodyModel.momentum;
            [A, B, trim] = linearize_hover(struct("propulsion", pp));
            ratio = [rotor.spin_dir] * pp.motor.rotor_inertia_kg_m2 / vehicle.inertia_kg_m2(3, 3);
            lag = (1 / pp.time_constant_up_s + 1 / pp.time_constant_down_s) / 2;
            slope = [rotor.spin_dir] * 2 * pp.rotor_moment_coeff_nm_s2 / vehicle.inertia_kg_m2(3, 3) .* trim.rotor_speed_rad_s';
            testCase.verifyEqual(B(13, :), ratio * lag, "RelTol", testCase.RelTol);
            testCase.verifyEqual(A(13, 14:17), slope - ratio * lag, "RelTol", testCase.RelTol);
            A(13, 14:17) = A0(13, 14:17);
            B(13, :) = B0(13, :);
            testCase.verifyEqual(A, A0, "AbsTol", 1e-8);
            testCase.verifyEqual(B, B0, "AbsTol", 1e-8);
        end

        function rotorMomentumAddsTheGyroscopicTorque(testCase)
            % Rotor 1 with 0.9 of the thrust and torque turns faster, so the rotors have a net momentum h = J_r sum(s_i w_i)
            % along the axis [0; 0; -1]: moment h [q; -p; 0]. Inertia with a product Ixz: every torque goes through its inverse.
            [vehicle, rotor, pp] = trimLinearizeTest.params();
            vehicle.inertia_kg_m2(1, 3) = 2e-3;
            vehicle.inertia_kg_m2(3, 1) = 2e-3;
            rotor(1).thrust_scale = 0.9;
            rotor(1).torque_scale = 0.9;
            pp.level.rotor_body = propulsion.RotorBodyModel.momentum;
            [A, B, trim] = linearize_hover(struct("vehicle", vehicle, "rotor", rotor, "propulsion", pp));
            h = pp.motor.rotor_inertia_kg_m2 * [rotor.spin_dir] * trim.rotor_speed_rad_s;
            testCase.verifyGreaterThan(abs(h), 1e-3);
            lag = (1 / pp.time_constant_up_s + 1 / pp.time_constant_down_s) / 2;
            testCase.verifyEqual(A(11:13, 11:13), vehicle.inertia_kg_m2 \ (h * [0 1 0; -1 0 0; 0 0 0]), "AbsTol", 1e-6);
            testCase.verifyEqual(B(11:13, :), vehicle.inertia_kg_m2 \ ([0; 0; 1] * [rotor.spin_dir] * pp.motor.rotor_inertia_kg_m2 * lag), ...
                "AbsTol", 1e-6);
        end
    end

    methods
        function verifyHandModel(testCase, A, B, vehicle, rotor, pp, w)
            [Ahand, Bhand] = trimLinearizeTest.handModel(vehicle, rotor, pp, w);
            used = abs(Ahand) > 1e-12;   % a hub on an axis gives an entry of about 1e-17, zero by hand
            testCase.verifyEqual(A(used), Ahand(used), "RelTol", testCase.RelTol);
            testCase.verifyEqual(B(Bhand ~= 0), Bhand(Bhand ~= 0), "RelTol", testCase.RelTol);
            testCase.verifyLessThanOrEqual(max(abs(A(~used))), 1e-8, "entries that are zero by hand");
            testCase.verifyLessThanOrEqual(max(abs(B(Bhand == 0))), 1e-8, "entries that are zero by hand");
        end
    end

    methods (Static)
        function [vehicle, rotor, pp] = params()
            vehicle = rigid_body_params().rigid_body_params;
            entries = rotor_params();
            rotor = entries.p_rotor;
            pp = entries.p_propulsion;
        end

        function rotor = tiltedRotors(rotor, tilt_deg)
            axis = propulsion.motorAxes([rotor.position_frd_m], [rotor.spin_dir], tilt_deg);
            for i = 1:numel(rotor), rotor(i).axis_frd = axis(:, i); end
        end

        function [A, B] = handModel(vehicle, rotor, pp, w)
            % w: Nx1 trim speeds
            n = numel(rotor);
            m = vehicle.mass_kg;
            g = vehicle.gravity_m_s2;
            J = vehicle.inertia_kg_m2;   % diagonal
            A = zeros(13 + n);
            B = zeros(13 + n, n);
            A(1:3, 4:6) = eye(3);
            A(4, 9) = -2 * g;
            A(5, 8) = 2 * g;
            A(8:10, 11:13) = 0.5 * eye(3);
            for i = 1:n
                c = 13 + i;
                slope = 2 * rotor(i).thrust_scale * pp.motor_thrust_coeff_n_s2 * w(i);   % dT/dw
                r = rotor(i).position_frd_m;
                lag = (1 / pp.time_constant_up_s + 1 / pp.time_constant_down_s) / 2 / rotor(i).time_constant_scale;
                A(6, c) = -slope / m;
                A(11, c) = -r(2) * slope / J(1, 1);
                A(12, c) = r(1) * slope / J(2, 2);
                A(13, c) = rotor(i).spin_dir * 2 * rotor(i).torque_scale * pp.rotor_moment_coeff_nm_s2 * w(i) / J(3, 3);
                A(c, c) = -lag;
                B(c, i) = lag;
            end
        end

        function calls = toolboxCalls(text)
            % Calls "name(" or "@name" of the public functions of the three products (R2025b), and their block libraries.
            % Class and option names that no other code uses also count without a parenthesis. Whole-line comments are skipped. Package or field access (frames.name, s.name) is not a call to them.
            names = ["airspeed", "alphabeta", "angle2dcm", "angle2quat", "angle2rod", "atmos\w+", "conv(acc|angacc|ang|" + ...
                "angvel|density|force|length|mass|pres|temp|vel)", "correctairspeed", "datcomimport", "dcm2\w+", ...
                "dcmbody2\w+", "dcmecef2ned", "dcmeci2ecef", "decyear", "dpressure", "ecef2lla", "eci2aer", "eci2lla", ...
                "flat2lla", "geoc2geod", "geocradius", "geod2geoc", "geoid\w+", "gravity(centrifugal|sphericalharmonic|" + ...
                "wgs84|zonal)", "igrf\w+", "juliandate", "lla2\w+", "machnumber", "planetEphemeris", ...
                "quat(2angle|2dcm|2rod|conj|divide|exp|interp|inv|log|mod|multiply|normalize|norm|power|rotate)", ...
                "rod2\w+", "rrdelta", "rrsigma", "rrtheta", "wrldmagm", "Aero\.\w+", ...
                "findop\w*", "frestimate\w*", "getlinio", "getlinplant", "linearize", "linearizeOptions", "linio", ...
                "linlft\w*", "linquery\w*", "setlinio", "slLinearizer", "slTuner\w*", "operspec", "operpoint", ...
                "uav[A-Z]\w+", "mavlink\w+", "multirotor\w*", "fixedwing\w*", "ulogreader", "ardupilotreader", ...
                "controllerVFH3D", "coverageDecomposition", "flightLogSignalMapping", "roadrunner"];
            lines = splitlines(string(text));
            lines = lines(~startsWith(strip(lines), "%"));
            group = "(" + strjoin(names, "|") + ")";
            library = "\<" + "(aero" + "lib\w*|uav" + "lib\w*|slctrl" + "blks\w*)";
            text = strjoin(lines, newline);
            bare = "(?<![\w.""])(uav[A-Z]\w+|Aero\.\w+|linearize" + "Options|slLin" + "earizer|slTun" + "er\w*)\>";
            pattern = "(?<![\w.])" + group + "\s*\(|@" + group + "\>|" + library + "|" + bare;
            calls = reshape(regexp(text, pattern, "match"), [], 1);
        end
    end
end
