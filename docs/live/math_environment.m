%[text] # Surroundings and energy: air, wind, body drag, battery
%[text] What the vehicle flies through and what feeds its motors. Each part has a simple level, used in the normal flight, and more detailed ones that you choose with `cfg.levels`.
%[text] Every section has the same four parts: the equations, the lines of `src/` that compute them, the parameters, and a run of the same functions with a plot. The values come from `config/` when you run the page.
[p, k] = home_setup();
%%
%[text] %[text:anchor:air_density] ## Air density
%[text] Thrust, torque and drag all grow with the density $ \\rho $ of the air. Block: `vehicle/physics/air_density`, functions: [airDensity.m](../../src/+plant/airDensity.m), which takes the height, and [airDensity.m](../../src/+env/airDensity.m) with the law.
%[text] ### Level isaSeaLevel (L0): a constant
%[text]{"align":"center"} $ \\rho = \\rho\_0 $
%[text] ### Level isaAltitude (L1): the standard atmosphere
%[text] The altitude above the sea is $ h = h\_0 - z $, because z points down. The temperature falls by the rate $ L $ and the pressure follows from the weight of the air above. $ T\_0 $, $ p\_0 $, $ L $, $ g\_0 $ and $ R $ are the constants of the ISA, written in the code, and $ \\Delta T $ is a warmer or colder day:
%[text]{"align":"center"} $ T\_s = T\_0 + \\Delta T, \\qquad T = T\_s - L\\,h $
%[text]{"align":"center"} $ p = p\_0\\left(\\frac{T}{T\_s}\\right)^{g\_0/(R L)}, \\qquad \\rho = \\frac{p}{R\\,T} $
%[text] ```matlabCodeExample
%[text] % src/+env/airDensity.m
%[text] seaLevelT = T0 + dT;
%[text] T = seaLevelT - L * h;
%[text] p = p0 * (T / seaLevelT)^(g0 / (R * L));
%[text] rho = p / (R * T);
%[text] ```
%[text] ### Symbols
%[text:table]
%[text] | Symbol | Meaning | Unit | Parameter |
%[text] | --- | --- | --- | --- |
%[text] | $ \\rho\_0 $ | density of level L0 | kg/m³ | `air_density_kg_m3` |
%[text] | $ \\Delta T $ | difference to the standard temperature | K | `temperature_offset_k` |
%[text] | $ h\_0 $ | altitude of the NED origin above the sea | m | `origin_altitude_amsl_m` |
%[text:table]
home_values(p, k, "p.environment." + ["air_density_kg_m3" "temperature_offset_k" "origin_altitude_amsl_m"])
%[text] ### Run it: density against altitude
altitude = linspace(0, 3000, 61);
L1 = p.environment;
L1.level.atmosphere = env.AtmosphereModel.isaAltitude;
hot = L1;
hot.temperature_offset_k = 20;
[rho0, rho1, rhoHot] = deal(zeros(size(altitude)));
for n = 1:numel(altitude)
    rho0(n) = env.airDensity(altitude(n), p.environment);
    rho1(n) = env.airDensity(altitude(n), L1);
    rhoHot(n) = env.airDensity(altitude(n), hot);
end
plot(altitude, rho0, "k--", altitude, rho1, altitude, rhoHot, LineWidth=1.5)
xlabel("Altitude above the sea (m)")
ylabel("Air density (kg/m^3)")
legend("isaSeaLevel (L0)", "isaAltitude (L1)", "L1, 20 K warmer", Location="southwest")
grid on
%[text] **What the plot shows.** Both levels agree at the sea on a standard day. The rotors lose thrust in the same ratio as the density, higher up and on a hot day.
%%
%[text] %[text:anchor:wind] ## Wind
%[text] Block: `vehicle/wind_and_truth/wind`, functions: [windStep.m](../../src/+plant/windStep.m), [drydenStep.m](../../src/+env/drydenStep.m) and [drydenParameters.m](../../src/+env/drydenParameters.m).
%[text] ### Level steady (L0): a constant wind
%[text]{"align":"center"} $ \\vec{w} = \\vec{w}\_{mean} $
%[text] ### Level dryden (L1): mean wind and gusts
%[text] The gusts follow the Dryden model for low altitude (MIL-F-8785C). Their size $ \\sigma $ and length $ L $ depend on the height above the ground $ h $, which is kept inside the range of the model, and on the horizontal mean wind $ W $. With $ c $ growing in a straight line with $ h $, and $ W/10 $ as the vertical size:
%[text]{"align":"center"} $ L\_u = L\_v = \\frac{h}{c^{6/5}}, \\qquad L\_w = h, \\qquad \\sigma\_w = \\frac{W}{10}, \\qquad \\sigma\_u = \\sigma\_v = \\frac{\\sigma\_w}{c^{2/5}} $
%[text] ```matlabCodeExample
%[text] % src/+env/drydenParameters.m
%[text] horizontal = h / c^1.2;
%[text] length_scale_m = [horizontal; horizontal; h];
%[text] sigmaW = 0.1 * wind_speed_20ft_m_s;
%[text] sigmaU = sigmaW / c^0.4;
%[text] intensity_m_s = [sigmaU; sigmaU; sigmaW];
%[text] ```
%[text] White noise $ \\eta $ with a fixed seed (block `scenario/clock_and_wind_noise/wind_noise`) goes through one filter per axis. The vehicle passes a gust of the length $ L $ faster when it moves faster through the air, so each filter works with the ratio $ r = V\\Delta t/L $. The gust along the wind has a first-order filter:
%[text]{"align":"center"} $ x^{+} = e^{-r}\\,x + \\sqrt{1 - e^{-2r}}\\;\\eta, \\qquad w\_u = \\sigma\_u\\,x $
%[text] The gusts across the wind and up have a second-order filter, with $ n = \\eta/\\sqrt{r} $:
%[text]{"align":"center"} $ x\_1^{+} = e^{-r}x\_1 + (1 - e^{-r})\\,n, \\qquad x\_2^{+} = e^{-r}x\_2 + r\\,e^{-r}x\_1 + (1 - e^{-r} - r\\,e^{-r})\\,n $
%[text]{"align":"center"} $ w\_{v,w} = \\sigma\_{v,w}\\left(\\sqrt{3}\\,x\_1 + (1 - \\sqrt{3})\\,x\_2\\right) $
%[text] Both are the exact solutions of the Dryden filters for a noise that is constant over one step. The gusts are turned into the direction of the mean wind and added to it: $ \\vec{w} = \\vec{w}\_{mean} + R\_z(\\psi\_w)\\,(w\_u,\\; w\_v,\\; w\_w) $.
%[text] ```matlabCodeExample
%[text] % src/+env/drydenStep.m
%[text] gust = [sigma(1) * s.longitudinal; sigma(2) * secondOrderOutput(s.lateral); sigma(3) * secondOrderOutput(s.vertical)];
%[text] windAxes = frames.quatFromBodyZYaw([0; 0; 1], atan2(meanWind(2), meanWind(1)));
%[text] wind_ned_m_s = meanWind + frames.rotateBodyToWorld(windAxes, gust);
%[text] s.longitudinal = exp(-ratio(1)) * s.longitudinal + sqrt(-expm1(-2 * ratio(1))) * eta(1);
%[text] % ...
%[text] y = sqrt(3) * x(1) + (1 - sqrt(3)) * x(2);
%[text] % ...
%[text] next = [phi * x(1) + gain * n; phi * x(2) + ratio * phi * x(1) + (gain - ratio * phi) * n];
%[text] ```
%[text] ### Run it: one minute of gusts at two heights
%[text] The vehicle hovers in a mean wind to the north. Change `meanWind` or `seed` and run the section again; the same seed always gives the same gusts.
meanWind = 6;
seed = 1;
heights = [5 50];
L1 = p.environment;
L1.level.wind = env.WindModel.dryden;
L1.wind_ned_m_s = [meanWind; 0; 0];
t = 0:p.dt1:60;
eta = env.windWhiteNoise(seed, numel(t));
north = zeros(numel(heights), numel(t));
for m = 1:numel(heights)
    x = [0; 0; -heights(m); zeros(3, 1); 1; zeros(6, 1)];
    s = env.drydenStepInit();
    for n = 1:numel(t)
        [wind, s] = plant.windStep(x, eta(:, n), s, L1, 0, p.dt1);
        north(m, n) = wind(1);
    end
end
plot(t, meanWind * ones(size(t)), "k--", t, north, LineWidth=1.2)
xlabel("Time (s)")
ylabel("Wind to the north (m/s)")
legend(["steady (L0)", "dryden (L1), " + heights + " m"], Location="southoutside", Orientation="horizontal")
grid on
%[text] **What the plot shows.** Close to the ground the gusts are stronger and change faster. Higher up they are longer and softer.
%%
%[text] %[text:anchor:relative_air] ## Air as the vehicle feels it
%[text] The rotors and the body feel the motion through the air, not over the ground. Block: `vehicle/physics/rotor_environment_step`, function: [rotorEnvironment.m](../../src/+plant/rotorEnvironment.m).
%[text]{"align":"center"} $ \\vec{v}\_{air} = R(q)^T\\,(\\vec{v} - \\vec{w}), \\qquad h = z\_{ground} - z, \\qquad \\hat{d} = R(q)^T\\,\\hat{e}\_3 $
%[text] $ \\hat{d} $ is the direction down in the body frame. The ground effect of the propeller uses $ h $ and $ \\hat{d} $.
%[text] ```matlabCodeExample
%[text] % src/+plant/rotorEnvironment.m
%[text] "air_velocity_frd_m_s", frames.rotateWorldToBody(q, x(4:6) - wind_ned_m_s), ...
%[text] "body_rates_frd_rad_s", x(11:13), ...
%[text] "height_agl_m", ground_z_ned_m - x(3), ...
%[text] "down_axis_frd", frames.rotateWorldToBody(q, [0; 0; 1]));
%[text] ```
%%
%[text] %[text:anchor:body_drag] ## Drag of the airframe
%[text] Block: `vehicle/physics/body_aero`, function: [bodyDrag.m](../../src/+aero/bodyDrag.m). At the level none (L0) there is no force. The drag of the propellers is on the rotor page.
%[text] ### Level quadraticDrag (L1)
%[text] The force points against the motion through the air. Each body axis has its own drag area $ A = C\_D S $, and the full speed multiplies all three, so a sideways wind also raises the drag along x:
%[text]{"align":"center"} $ \\vec{F} = -\\frac{1}{2}\\,\\rho\\,\\left\\|\\vec{v}\_{air}\\right\\|\\,(\\vec{A} \\circ \\vec{v}\_{air}), \\qquad \\vec{\\tau} = 0 $
%[text] ```matlabCodeExample
%[text] % src/+aero/bodyDrag.m
%[text] speed = sqrt(v(1)^2 + v(2)^2 + v(3)^2);
%[text] body_aero.force_frd_n = -0.5 * rotor_environment.air_density_kg_m3 * speed * (p_body_aero.drag_area_m2 .* v);
%[text] ```
home_values(p, k, "p.body_aero_params.drag_area_m2")
%[text] ### Run it: drag against air speed
airspeed = linspace(0, 15, 61);
L1 = p.body_aero_params;
L1.level.body_aero = aero.BodyAeroModel.quadraticDrag;
drag = zeros(2, numel(airspeed));
for n = 1:numel(airspeed)
    for m = 1:2
        direction = [m == 1; 0; m == 2];
        x = [zeros(3, 1); airspeed(n) * direction; 1; zeros(6, 1)];
        air = plant.rotorEnvironment(x, zeros(3, 1), p.environment.air_density_kg_m3, 0);
        force = aero.bodyDrag(air, L1).force_frd_n;
        drag(m, n) = norm(force);
    end
end
plot(airspeed, drag, LineWidth=1.5)
xlabel("Air speed (m/s)")
ylabel("Drag (N)")
legend("Forward or sideways", "Up or down", Location="northwest")
grid on
%[text] **What the plot shows.** Twice the speed gives four times the drag. The body has more drag up and down, because the air sees it from its large side.
%%
%[text] %[text:anchor:battery] ## Battery
%[text] The battery gives the voltage of the bus that feeds the four ESCs. Block: `vehicle/physics/battery`, functions: [batteryStep.m](../../src/+power/batteryStep.m) and [openCircuitVoltage.m](../../src/+power/openCircuitVoltage.m).
%[text] ### Level idealSource (L0)
%[text] The bus voltage is constant and there is no state of charge.
%[text] ### Level rint (L1): resistance and charge
%[text] The voltage of a cell without load, $ U\_{oc} $, comes from a table over the state of charge $ S $, with straight lines between the points. The pack has $ N\_s $ cells in series and $ N\_p $ in parallel:
%[text]{"align":"center"} $ V\_{bus} = N\_s\\,U\_{oc}(S) - R\\,i, \\qquad R = \\frac{N\_s}{N\_p}R\_c + R\_w $
%[text]{"align":"center"} $ S^{+} = S - \\frac{i\\,\\Delta t}{3600\\,N\_p\\,C} $
%[text] ### Level thevenin (L2): slow recovery
%[text] A second voltage $ V\_1 $ builds up with the time constant $ \\tau\_1 $ and makes the pack recover slowly after a load:
%[text]{"align":"center"} $ V\_{bus} = N\_s\\,U\_{oc}(S) - R\\,i - V\_1, \\qquad V\_1^{+} = V\_1 + (1 - e^{-\\Delta t/\\tau\_1})\\left(\\frac{N\_s}{N\_p}R\_1\\,i - V\_1\\right) $
%[text] ```matlabCodeExample
%[text] % src/+power/batteryStep.m
%[text] resistance = cellRatio * p_battery.ohmic_resistance_cell_ohm + p_battery.wiring_resistance_ohm;
%[text] voltage = p_battery.cells_in_series * power.openCircuitVoltage(state_of_charge, p_battery) - resistance * current_a;
%[text] if p_battery.level.battery == power.BatteryModel.thevenin
%[text]     voltage = voltage - s.polarization_voltage_v;
%[text]     settled = cellRatio * p_battery.polarization_resistance_cell_ohm * current_a;
%[text]     s.polarization_voltage_v = s.polarization_voltage_v ...
%[text]         - expm1(-dt / p_battery.polarization_time_constant_s) * (settled - s.polarization_voltage_v);
%[text] % ...
%[text] s.state_of_charge = state_of_charge ...
%[text]     - current_a * dt / (secondsPerHour * p_battery.cells_in_parallel * p_battery.cell_capacity_ah);
%[text] ```
%[text] ### The current and its one-step delay
%[text] The current is the sum over the four ESCs, $ i = \\sum\_n i\_{bat,n} $ (block `vehicle/physics/battery_current_sum`). The battery needs the current to give the voltage, and the motors need the voltage to give the current. The model breaks this circle: the battery uses the current of the step before. This is stable only when the gain once around the circle stays below one, for $ N $ rotors with the winding resistance $ R\_m $ and the ESC efficiency $ \\eta $; [checkFeedbackGain.m](../../src/+power/checkFeedbackGain.m) stops the run otherwise:
%[text]{"align":"center"} $ \\frac{N\\,R}{\\eta\\,R\_m} \< 1 $
%[text] ### Symbols
%[text:table]
%[text] | Symbol | Meaning | Unit | Parameter |
%[text] | --- | --- | --- | --- |
%[text] | $ V\_{bus} $ at L0 | constant bus voltage | V | `bus_voltage_v` |
%[text] | $ N\_s $, $ N\_p $ | cells in series, in parallel | 1 | `cells_in_series`, `cells_in_parallel` |
%[text] | $ C $ | capacity of a cell | A h | `cell_capacity_ah` |
%[text] | $ R\_c $, $ R\_w $ | resistance of a cell, of the wires | Ω | `ohmic_resistance_cell_ohm`, `wiring_resistance_ohm` |
%[text] | $ R\_1 $, $ \\tau\_1 $ | slow part: resistance of a cell, time constant | Ω, s | `polarization_resistance_cell_ohm`, `polarization_time_constant_s` |
%[text] | $ S $ | state of charge, start value | 1 | `initial_state_of_charge` |
%[text:table]
home_values(p, k, "p.battery_params." + ["bus_voltage_v" "cells_in_series" "cells_in_parallel" "cell_capacity_ah" "ohmic_resistance_cell_ohm" "wiring_resistance_ohm" "polarization_resistance_cell_ohm" "polarization_time_constant_s" "initial_state_of_charge"])
%[text] ### Run it: a load that goes on and off
%[text] The pack gives a constant current for one minute and rests for the next one, at all three levels.
load = 30;
t = 0:p.dt3:180;
current = load * (mod(t, 120) < 60);
levels = [power.BatteryModel.idealSource, power.BatteryModel.rint, power.BatteryModel.thevenin];
voltage = zeros(numel(levels), numel(t));
for m = 1:numel(levels)
    battery = p.battery_params;
    battery.level.battery = levels(m);
    s = power.batteryStepInit(battery);
    for n = 1:numel(t)
        [bus, ~, s] = power.batteryStep(current(n), s, battery, p.dt3);
        voltage(m, n) = bus.bus_voltage_v;
    end
end
charge = linspace(0, 1, 201);
tiledlayout(1, 2, TileSpacing="compact")
nexttile
plot(t, voltage, LineWidth=1.5)
xlabel("Time (s)")
ylabel("Bus voltage (V)")
legend("idealSource (L0)", "rint (L1)", "thevenin (L2)", Location="southoutside")
grid on
nexttile
plot(charge, arrayfun(@(S) power.openCircuitVoltage(S, p.battery_params), charge), LineWidth=1.5)
xlabel("State of charge (1)")
ylabel("Cell voltage without load (V)")
grid on
%[text] **What the plot shows.** L1 drops at once with the current and falls slowly as the charge goes down. L2 drops further during the load and needs time to recover. The cell voltage is flat in the middle and falls steeply when the pack is almost empty.

%[appendix]{"version":"1.0"}
%---
%[metadata:view]
%   data: {"layout":"inline"}
%---
