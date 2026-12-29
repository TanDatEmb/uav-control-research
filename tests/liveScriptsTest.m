classdef liveScriptsTest < matlab.unittest.TestCase
    % The live scripts of docs/live (issue #321) derive the mathematics of the model as a general form. These tests fail when
    % the theory and the functions of src/ disagree for one of several parameter sets, when a block of the schedule has no
    % section, when a parameter value is typed, or when a page does not run.

    properties (TestParameter)
        page = liveScriptsTest.pages()
    end

    properties
        Root (1,1) string
    end

    methods (TestClassSetup)
        function paths(testCase)
            testCase.Root = liveScriptsTest.root();
            original = path;
            testCase.addTeardown(@() path(original));
            addpath(fullfile(testCase.Root, "docs", "live", "experiments"), fullfile(testCase.Root, "tools"), fullfile(testCase.Root, "src"), genpath(fullfile(testCase.Root, "config")));
        end
    end

    methods (Test)
        function theoryNamesNoProductOrProgram(testCase, page)
            % The chapters are a general form: product, simulator and block names stand in the appendix only (Owner, issue #321).
            text = extractBefore(join(testCase.lines(page), newline) + newline + "%[text] ## Appendix", "%[text] ## Appendix");
            if page == "reference"
                return   % the reference page is about the program
            end
            prose = regexprep(join(splitlines(text), " "), "(?<=\])\(matlab:open_project_file\('[^']+'\)\)", "");   % a link target is a call, not prose (issue #369)
            names = regexp(prose, "(?i)px4|gazebo|x500|simulink|matlab|ardupilot|adr-\d|\<iso\>|\<mil-|\<apc\>|uiuc|dryden|\<(plant|ctrl|alloc|propulsion|env|power|aero|frames|estimator|models)\.\w|\w+/\w+/\w+|src/", "match");
            testCase.verifyEmpty(names, page + ": " + join(string(names), ", "));
        end

        function thePageSetsItsPathFirst(testCase, page)
            % A page also runs as the first one of a session: its first line of code calls home_setup.
            lines = strip(testCase.lines(page));
            code = lines(~startsWith(lines, "%") & lines ~= "");
            testCase.verifySubstring(code(1), "home_setup()");
        end

        function everyBlockOfTheScheduleHasASection(testCase)
            rows = models.firstFlightSchedule();
            rows = rows([rows.kind] == "function");
            blocks = models.pagePath([rows.scope] + "/" + [rows.block]);
            named = string.empty;
            for page = liveScriptsTest.pages()
                text = join(testCase.lines(page{1}), newline);
                named = [named, string(regexp(text, "(?<=`)[\w/]+/[\w/]+(?=`)", "match"))]; %#ok<AGROW>
            end
            noEquation = ["vehicle/physics/rotor_group/telemetry", ...   % packs signals of the other rotor blocks into one bus
                "vehicle/esc_status"];   % reports these signals later, at the rate of the ESC telemetry
            testCase.verifyEmpty(setdiff(blocks, [named, noEquation]), "Blocks without a section.");
            testCase.verifyEmpty(setdiff(named, blocks), "A page names a block that the model does not have.");
        end

        function docLinesPointToASection(testCase)
            % The help of a function names its section: "Doc: docs/live/<page>.m#<anchor>".
            found = 0;
            for f = reshape(dir(fullfile(testCase.Root, "src", "**", "*.m")), 1, [])
                target = regexp(fileread(fullfile(f.folder, f.name)), "%   Doc: (docs/\S+)#(\w+)", "tokens", "once");
                if ~isempty(target)
                    found = found + 1;
                    file = fullfile(testCase.Root, target{1});
                    testCase.assertTrue(isfile(file), f.name + ": missing " + target{1});
                    testCase.verifyTrue(contains(fileread(file), "[text:anchor:" + target{2} + "]"), f.name + ": no section " + target{2});
                end
            end
            testCase.verifyGreaterThan(found, 0);
        end

        function linksPointToFiles(testCase, page)
            % Issue #369: a relative link of a plain-text live script goes to the web browser, so a link to a file of the project
            % is `matlab:open_project_file('<path from the project folder>')`.
            text = join(testCase.lines(page), newline);
            testCase.verifyEmpty(regexp(regexprep(text, "\]\(matlab:open_project_file\('[^']+'\)\)", ""), "\]\((?!https?:|#)[^)]+\)", "match"), page + ": a link that opens the web browser");
            for target = string(regexp(text, "(?<=open_project_file\(')[^']+(?='\))", "match"))
                testCase.verifyTrue(isfile(fullfile(testCase.Root, target)), page + ": missing " + target);
            end
        end

        function pageHoldsNoParameterValue(testCase, page)
            % Every number in the text and the equations differs from every value of p and k, except whole numbers up to 10. The numbers of
            % sections ("### 4.8 ...") and of equations ("(12)") are not values, nor is the 60 in the conversion from rpm to rad/s.
            [p, k] = home_setup();
            values = unique(round([leaves(p), leaves(k)], 6));
            values = values(isfinite(values) & values ~= 0 & ~(values == round(values) & abs(values) <= 10));
            prose = testCase.lines(page);
            prose = regexprep(prose(startsWith(prose, "%[text]")), "(?<=\])\(matlab:open_project_file\('[^']+'\)\)", "");
            equations = unique(string(regexp(join(prose, " "), "(?<=qquad )\(\d+\)(?= \$)", "match")));   % "(12)" at the end of an equation
            prose = replace(regexprep(prose, "(#+) [\d.]+ ", "$1 "), equations, "");
            prose = replace(prose, "\\frac{60}{2\\pi", "\\frac{}{2\\pi");   % seconds of a minute over radians of a turn
            prose = replace(prose, "W\_{20}", "W");   % the index of the wind at twenty feet, not a value
            numbers = str2double(string(regexp(join(prose, " "), "(?<![\w.])-?\d+(\.\d+)?([eE][+-]?\d+)?(?![\d.])", "match")));
            typed = intersect(round(numbers, 6), values);
            testCase.verifyEmpty(typed, page + ": a value of config/ is typed: " + join(string(typed), ", "));
        end

        function theMotorChapterHoldsForOtherMotors(testCase)
            % Theory and model agree for motors far from the configured one, also where the gains are zero (a motor faster than
            % wanted) and where the voltage and not the command limits the speed.
            visible = get(groot, "defaultFigureVisible");
            testCase.addTeardown(@() set(groot, "defaultFigureVisible", visible));
            set(groot, "defaultFigureVisible", "off");
            before = findall(groot, "Type", "figure");
            testCase.addTeardown(@() close(setdiff(findall(groot, "Type", "figure"), before)));
            project = home_setup();
            large = {"Kv", 400, "Rm", 0.067, "i0", 1.3, "imax", 30, "ibrake", 30, "Jr", 2.5e-4, "Vbus", 22.2, "kQ", 6.1e-7, "omegah", 550};
            motors = {motor_data(project), motor_data(project, Jr=1.1e-4), motor_data(project, Rm=0.04), motor_data(project, Vbus=11.1), motor_data(project, imax=12), ...
                motor_data(project, Kv=1750, Rm=0.05, i0=1.2, imax=40, ibrake=40, Jr=1e-5, Vbus=22.2, kQ=2e-8, omegah=1000, omegamax=3000), ...
                motor_data(project, large{:}, omegamax=700), motor_data(project, large{:}, omegamax=1000, taum=0.05)};
            for n = 1:numel(motors)
                p = motors{n};
                r = motor_results(p);
                label = "motor " + n;
                testCase.verifyEqual([r.kp r.ki], [p.propulsion.motor.governor_kp p.propulsion.motor.governor_ki], "RelTol", 1e-9, label);
                steady = motor_steady_state(p);
                testCase.verifyEqual(steady.duty, steady.duty_theory, "RelTol", 0.01, label);
                testCase.verifyLessThanOrEqual(max(steady.duty_theory), 1 + 1e-9, label);
                small = motor_small_step(p);
                testCase.verifyEqual(small.dc, small.theory, "AbsTol", 0.01 * small.step, label);
                big = motor_large_step(p);
                testCase.verifyLessThanOrEqual(max(diff(big.dc)) / p.dt0, big.slope * (1 + 1e-6), label);
                if max(big.command) - min(big.command) > 1.5 * big.linear_step
                    testCase.verifyGreaterThan(max(diff(big.dc)) / p.dt0, 0.9 * big.slope, label);   % and the limit is reached
                end
                testCase.verifyLessThanOrEqual(max(big.current), p.propulsion.motor.esc_current_max_a * (1 + 1e-9), label);
            end
            testCase.verifyEqual(motor_results(motors{3}).kp, 0);   % the case without gains is among them
            testCase.verifyLessThan(motor_results(motors{4}).omega_top, project.propulsion.SIM_GZ_EC_MAX);   % and the one limited by the voltage
            testCase.verifyLessThan(motor_results(motors{5}).omega_top, project.propulsion.SIM_GZ_EC_MAX);   % and the one limited by the current
            testCase.verifyError(@() motor_data(project, imax=5), "motor_data:operatingSpeed");   % too little current to hover
            testCase.verifyEqual(motors{1}.propulsion.motor, project.propulsion.motor, "RelTol", 1e-12);   % an empty form is the project
        end

        function thePropellerChapterHoldsForOtherPropellers(testCase)
            % Theory and model agree for propellers from small and fast to large and slow, and the one climb curve holds for all.
            visible = get(groot, "defaultFigureVisible");
            testCase.addTeardown(@() set(groot, "defaultFigureVisible", visible));
            set(groot, "defaultFigureVisible", "off");
            before = findall(groot, "Type", "figure");
            testCase.addTeardown(@() close(setdiff(findall(groot, "Type", "figure"), before)));
            project = home_setup();
            propellers = {propeller_data(project), propeller_data(project, sigma=0.05, a=4.5), ...
                propeller_data(project, R=0.0635, kF=1.6e-6, kQ=2e-8, sigma=0.13, omegah=1000), ...
                propeller_data(project, R=0.19, kF=3.2e-5, kQ=6.1e-7, rho0=1, omegah=550)};
            for n = 1:numel(propellers)
                p = propellers{n};
                r = propeller_results(p);
                label = "propeller " + n;
                testCase.verifyEqual([r.pitch r.drag], [p.propulsion.blade.pitch_75_rad p.propulsion.blade.profile_drag_coeff], "RelTol", 1e-9, label);
                hover = propeller_hover(p);
                testCase.verifyEqual([hover.thrust hover.torque], [hover.thrust_theory hover.torque_theory], "RelTol", 1e-6, label);
                climb = propeller_climb(p);
                testCase.verifyEqual(climb.thrust, climb.theory, "RelTol", 1e-6, label);
                testCase.verifyEqual(climb.thrust, r.thrust * climb_thrust(climb.climb / r.v_h, r.q_h), "RelTol", 1e-6, label);
                step = 1e-4;
                testCase.verifyEqual((1 - climb_thrust(step, r.q_h)) / step * r.thrust / r.v_h, r.damping, "RelTol", 1e-3, label);
            end
        end

        function theBodyChapterHoldsForOtherVehicles(testCase)
            % Theory and model agree for vehicles from light to heavy, with three different moments of inertia and little damping.
            visible = get(groot, "defaultFigureVisible");
            testCase.addTeardown(@() set(groot, "defaultFigureVisible", visible));
            set(groot, "defaultFigureVisible", "off");
            before = findall(groot, "Type", "figure");
            testCase.addTeardown(@() close(setdiff(findall(groot, "Type", "figure"), before)));
            project = home_setup();
            vehicles = {body_data(project), body_data(project, m=0.3, Ixx=4e-4, Iyy=6e-4, Izz=9e-4, k=3000, c=30, mu=0.8), ...
                body_data(project, m=12, Ixx=0.5, Iyy=0.7, Izz=1.1, g=3.7, k=6e4, c=300, mu=0.3)};
            for n = 1:numel(vehicles)
                p = vehicles{n};
                label = "vehicle " + n;
                tilt = body_tilt(p);
                testCase.verifyEqual(tilt.angle, tilt.angle_theory, "AbsTol", 1e-3 * max(tilt.angle_theory), label);
                testCase.verifyEqual(tilt.velocity, tilt.velocity_theory, "AbsTol", 1e-3 * max(tilt.velocity_theory, [], "all"), label);
                free = body_free_rotation(p);
                testCase.verifyEqual(free.momentum, repmat(free.momentum(:, 1), 1, numel(free.time)), "AbsTol", 1e-6, label);
                testCase.verifyEqual(free.energy, ones(size(free.energy)), "AbsTol", 1e-6, label);
                fall = body_fall(p);
                testCase.verifyEqual(fall.depth, fall.depth_theory, "AbsTol", 0.01 * max(abs(fall.depth_theory)), label);
                testCase.verifyEqual(fall.force(end), 1, "AbsTol", 0.05, label);
                slide = body_slide(p);
                testCase.verifyEqual(slide.speed, slide.theory, "AbsTol", 0.05 * slide.speed(1), label);
            end
            testCase.verifyError(@() body_data(project, Izz=1), "body_data:inertia");
        end

        function theEnvironmentChapterHoldsForOtherValues(testCase)
            % Theory and model agree for calm and strong wind, light and heavy vehicles.
            visible = get(groot, "defaultFigureVisible");
            testCase.addTeardown(@() set(groot, "defaultFigureVisible", visible));
            set(groot, "defaultFigureVisible", "off");
            before = findall(groot, "Type", "figure");
            testCase.addTeardown(@() close(setdiff(findall(groot, "Type", "figure"), before)));
            project = home_setup();
            cases = {environment_data(project), ...
                environment_data(project, dT=20, W=12, h=100, m=12, Az=0.3), ...
                environment_data(project, dT=-15, W=2, h=4, m=0.3, Az=0.01), ...
                environment_data(project, W=3, W20=8, h=20)};
            testCase.verifyEqual(cellfun(@(p) p.environment.wind_speed_20ft_m_s, cases), [NaN NaN NaN 8]);   % NaN: the mean wind
            strength = [5 12 2 8];   % W_20, m/s
            for n = 1:numel(cases)
                p = cases{n};
                r = environment_results(p);
                label = "case " + n;
                density = environment_density(p);
                testCase.verifyEqual(density.density, density.theory, "RelTol", 1e-9, label);
                [scale, sigma] = env.drydenParameters(p.gust_height_m, strength(n));
                testCase.verifyEqual([scale sigma], [r.length r.sigma], "RelTol", 1e-9, label);
                gusts = environment_gusts(p);
                testCase.verifyEqual([gusts.along gusts.vertical], [gusts.along_theory gusts.vertical_theory], "AbsTol", 0.15, label);
                falling = environment_fall(p);
                testCase.verifyEqual(falling.speed, falling.theory, "AbsTol", 0.005 * r.fall, label);
            end
        end

        function theBatteryChapterHoldsForOtherBatteries(testCase)
            % Theory and program agree for small and large batteries, a used one, another voltage curve and no slow part.
            visible = get(groot, "defaultFigureVisible");
            testCase.addTeardown(@() set(groot, "defaultFigureVisible", visible));
            set(groot, "defaultFigureVisible", "off");
            before = findall(groot, "Type", "figure");
            testCase.addTeardown(@() close(setdiff(findall(groot, "Type", "figure"), before)));
            project = home_setup();
            cases = {battery_data(project), ...
                battery_data(project, Ns=12, Np=2, Qn=16, R0=1e-3, Rw=0, tau1=60, P=3000, N=8, Rm=0.1, Vbus=44), ...
                battery_data(project, Ns=3, Qn=0.8, S0=0.7, R0=0.02, R1=0.01, tau1=10, P=60, Rm=0.5), ...
                battery_data(project, S=[0 0.5 1], Voc=[2.5 3.2 3.4], R1=0)};
            for n = 1:numel(cases)
                p = cases{n};
                r = battery_results(p);
                label = "case " + n;
                testCase.verifyEqual(r.loaded * r.current, p.load_power_w, "RelTol", 1e-9, label);   % equation (8)
                testCase.verifyEqual(r.loaded / r.voltage, (1 + sqrt(1 - p.load_power_w / r.power_max)) / 2, "RelTol", 1e-9, label);
                for run = {battery_discharge(p), battery_load_step(p)}
                    testCase.verifyEqual(run{1}.voltage, run{1}.theory, "RelTol", 1e-6, label);
                end
                b = p.battery_params;
                energy = b.cells_in_series * r.charge * integral(@(s) interp1(b.ocv_soc_breakpoints, b.ocv_cell_v, s), 0, b.initial_state_of_charge, "Waypoints", b.ocv_soc_breakpoints(b.ocv_soc_breakpoints < b.initial_state_of_charge));
                testCase.verifyEqual(r.energy, energy, "RelTol", 1e-6, label);
                lasting = battery_power(p);
                testCase.verifyEqual(lasting.voltage, lasting.voltage_theory, "AbsTol", 1e-6 * r.voltage, label);
                testCase.verifyEqual(lasting.power, lasting.power_theory, "AbsTol", 1e-6 * r.power_max, label);
                testCase.verifyLessThanOrEqual(max(lasting.power), r.power_max * (1 + 1e-9), label);
                loop = battery_loop(p);
                testCase.verifyEqual(loop.error, loop.theory, "AbsTol", 1e-9 * r.voltage, label);
                testCase.verifyEqual(power.checkFeedbackGain(b, p.motor_resistance_ohm, 1, p.motor_count), r.loop, "RelTol", 1e-12, label);
            end
            testCase.verifyError(@() battery_data(project, P=1e6), "battery_data:power");
            testCase.verifyError(@() battery_data(project, S=[0 1], Voc=[3.5 3]), "power:params");
        end

        function theFramesChapterHoldsForOtherAttitudes(testCase)
            visible = get(groot, "defaultFigureVisible");
            testCase.addTeardown(@() set(groot, "defaultFigureVisible", visible));
            set(groot, "defaultFigureVisible", "off");
            before = findall(groot, "Type", "figure");
            testCase.addTeardown(@() close(setdiff(findall(groot, "Type", "figure"), before)));
            home_setup();
            for c = {[0 0 0 1 0 0], [20 -15 40 1 2 3], [-170 80 -100 -5 0.5 2]}
                q = attitude_from_angles(c{1}(1), c{1}(2), c{1}(3));
                testCase.verifyEqual(frames.radToDeg(frames.quatToEuler(q)), c{1}(1:3)', "AbsTol", 1e-9);
                v = [1; -2; 3];
                turned = frames.quatMultiply(frames.quatMultiply(q, [0; v]), frames.quatConjugate(q));   % equation (3)
                testCase.verifyEqual(frames.rotateBodyToWorld(q, v), turned(2:4), "AbsTol", 1e-12);
                turning = turning_attitude(q, c{1}(4:6)');
                testCase.verifyEqual(turning.attitude, turning.theory, "AbsTol", 1e-4);
                err = attitude_error(c{1}(4:6)');
                testCase.verifyEqual(err.error, err.theory, "AbsTol", 1e-9);
            end
        end

        function theAllocationChapterHoldsForOtherVehicles(testCase)
            % The closed results agree with the program for a square, a wide and a long vehicle, light and heavy.
            visible = get(groot, "defaultFigureVisible");
            testCase.addTeardown(@() set(groot, "defaultFigureVisible", visible));
            set(groot, "defaultFigureVisible", "off");
            before = findall(groot, "Type", "figure");
            testCase.addTeardown(@() close(setdiff(findall(groot, "Type", "figure"), before)));
            project = home_setup();
            vehicles = {allocation_data(project), allocation_data(project, lx=0.1, ly=0.15, m=1.2, omegamin=0), allocation_data(project, lx=0.06, ly=0.2), ...
                allocation_data(project, lx=0.3, ly=0.2, ctauf=0.03, kF=3e-5, m=8, omegamin=100, omegamax=900, f=0.4)};
            testCase.verifyError(@() allocation_data(project, lx=0.04, ly=0.2), "allocation_data:arms");   % outside the range of (7)
            for n = 1:numel(vehicles)
                p = vehicles{n};
                r = allocation_results(p);
                label = "vehicle " + n;
                testCase.verifyEqual(abs(p.M(:, [1 2 3])), repmat([r.a_x r.a_y 1], 4, 1), "AbsTol", 1e-9, label);
                growing = allocation_roll(p);
                testCase.verifyEqual([growing.roll; growing.thrust], [growing.roll_theory; growing.thrust_theory], "AbsTol", 1e-9, label);
                limits = allocation_limits(p);
                testCase.verifyEqual([limits.roll; limits.yaw], [limits.roll_theory; limits.yaw_theory], "AbsTol", 1e-9, label);
                curve = allocation_thrust_curve(p);
                testCase.verifyEqual(curve.share, curve.theory, "AbsTol", 1e-9, label);
                testCase.verifyEqual(curve.share(3, :), curve.command, "AbsTol", 1e-9, label);   % exactly linear
                full = r.high - r.low;
                B = alloc.effectivenessMatrix(p.alloc) / p.alloc.CA_ROTOR0_CT;
                testCase.verifyEqual(sum(abs(B(1:3, :)), 2) / 2 * full, [r.roll; r.pitch; r.yaw], "RelTol", 1e-9, label);
            end
        end

        function theControlChapterHoldsForOtherVehicles(testCase)
            % Theory and controllers agree for a quick small and a slow large vehicle with their own gains.
            visible = get(groot, "defaultFigureVisible");
            testCase.addTeardown(@() set(groot, "defaultFigureVisible", visible));
            set(groot, "defaultFigureVisible", "off");
            before = findall(groot, "Type", "figure");
            testCase.addTeardown(@() close(setdiff(findall(groot, "Type", "figure"), before)));
            [project, gains] = home_setup();
            sets = {control_data(project, gains), ...
                control_data(project, gains, b=600, taum=0.01, Prate=0.06, Irate=0.1, Drate=5e-4, Patt=8, Pvel=3, Ivel=1, Dvel=0.1, Ppos=1.5, vmax=6, tilt=30), ...
                control_data(project, gains, b=60, taum=0.05, Prate=0.2, Irate=0.1, Drate=0.01, Patt=2.5, Pvel=1.2, Ivel=0.2, Dvel=0, Ppos=0.5, vmax=15, tilt=20)};
            for n = 1:numel(sets)
                c = sets{n};
                label = "set " + n;
                rate = control_rate_step(c);
                testCase.verifyEqual(rate.rate, rate.theory, "AbsTol", 0.03 * rate.step, label);
                attitude = control_attitude_step(c);
                testCase.verifyEqual(attitude.angle, attitude.theory, "AbsTol", 0.03 * attitude.step, label);
                small = control_position_step(c);
                testCase.verifyEqual(small.position, small.theory, "AbsTol", 0.03 * small.step, label);
                large = control_large_step(c);
                testCase.verifyLessThanOrEqual(max(abs(large.acceleration)), large.limit_acceleration * (1 + 1e-6), label);
                testCase.verifyEqual(max(large.speed), large.limit_speed, "RelTol", 0.1, label);
            end
        end

        function theMissionChapterHoldsForOtherValues(testCase)
            visible = get(groot, "defaultFigureVisible");
            testCase.addTeardown(@() set(groot, "defaultFigureVisible", visible));
            set(groot, "defaultFigureVisible", "off");
            before = findall(groot, "Type", "figure");
            testCase.addTeardown(@() close(setdiff(findall(groot, "Type", "figure"), before)));
            [project, gains] = home_setup();
            sets = {mission_data(project, gains), mission_data(project, gains, fc=80, fd=40, tspool=0.5, tramp=5, vmax=1.5, Pv=6, vland=0.4)};
            for n = 1:numel(sets)
                c = sets{n};
                label = "set " + n;
                filters = mission_filters(c);
                testCase.verifyEqual(filters.rate, filters.rate_theory, "AbsTol", 0.05, label);
                testCase.verifyEqual(filters.acceleration, filters.acceleration_theory, "AbsTol", 1e-9, label);
                takeoff = mission_takeoff(c);
                climbing = takeoff.time > c.gains.COM_SPOOLUP_TIME + 0.1;
                rise = c.gains.MPC_Z_VEL_MAX_UP + c.g / c.gains.MPC_Z_VEL_P_ACC;
                testCase.verifyEqual(takeoff.limit(climbing), takeoff.theory(climbing), "AbsTol", 0.02 * rise, label);
                r = mission_results(c);   % at the lift-off (8), the request (6) with its integral part equals hover
                ramp = linspace(0, r.lift, 2001);
                climb = r.start + r.slope * ramp;
                testCase.verifyEqual(c.gains.MPC_Z_VEL_P_ACC * climb(end) + c.gains.MPC_Z_VEL_I_ACC * trapz(ramp, climb), 0, "AbsTol", 1e-6 * c.g, label);
                testCase.verifyEqual(liveScriptsTest.liftOff(c), c.gains.COM_SPOOLUP_TIME + r.lift, "AbsTol", 3 * c.dt3, label);   % (8) and the controller itself
                touchdown = mission_touchdown(c);
                for stage = 1:3
                    testCase.verifyEqual(touchdown.time(find(touchdown.flags(stage, :), 1)), stage / 3 * touchdown.theory, "AbsTol", 5 * c.dt3, label);
                end
            end
            testCase.verifyError(@() mission_data(project, gains, Iv=50), "mission_data:ramp");
        end

        function pageRuns(testCase, page)
            % Each page runs on its own from its first line and leaves no figure window behind.
            before = findall(groot, "Type", "figure");
            visible = get(groot, "defaultFigureVisible");
            testCase.addTeardown(@() set(groot, "defaultFigureVisible", visible));
            set(groot, "defaultFigureVisible", "off");
            testCase.addTeardown(@() close(setdiff(findall(groot, "Type", "figure"), before)));
            evalc("runPage(fullfile(testCase.Root, ""docs"", ""live"", page + "".m""))");
        end
    end

    methods
        function text = lines(testCase, page)
            text = readlines(fullfile(testCase.Root, "docs", "live", page + ".m"));
        end
    end

    methods (Static)
        function time = liftOff(c)
            % Time from arming until the position controller asks for the hover thrust, for a vehicle that stands on the ground.
            g = c.gains;
            target = struct("timestamp", uint64(0), "position", [0; 0; -5], "velocity", NaN(3, 1), "acceleration", NaN(3, 1), "yaw", 0, "yawspeed", NaN);
            ramp = ctrl.takeoffStepInit(g, false);
            s = ctrl.positionControlInit(g, false);
            for time = 0:c.dt3:g.COM_SPOOLUP_TIME + g.MPC_TKO_RAMP_T
                lpos = ideal_position([zeros(6, 1); 1; zeros(6, 1)], time, c.g, g, c.dt3);
                [status, up, ramp] = ctrl.takeoffStep(true, false, target, lpos, ramp, g, c.dt3);
                [~, lpos_sp, ~, s] = ctrl.positionControl(lpos, target, status.takeoff_state, up, false, NaN, s, g, c.dt3);
                if -lpos_sp.thrust(3) >= g.MPC_THR_HOVER
                    return
                end
            end
            time = NaN;
        end

        function folder = root()
            folder = string(fileparts(fileparts(mfilename("fullpath"))));
        end

        function names = pages()
            files = dir(fullfile(liveScriptsTest.root(), "docs", "live", "*.m"));
            names = cellstr(erase(string({files.name}), ".m"));
        end
    end
end

function runPage(file)
    run(char(file));
end

function values = leaves(s)
    % Every numeric value inside a struct (struct arrays and nested structs included).
    values = [];
    for field = reshape(string(fieldnames(s)), 1, [])
        for item = reshape(s.(field), 1, [])
            if isstruct(item)
                values = [values, leaves(item)]; %#ok<AGROW>
            elseif (isnumeric(item) || islogical(item)) && ~isenum(item)
                values = [values, double(item(:)')]; %#ok<AGROW>
            end
        end
    end
end
