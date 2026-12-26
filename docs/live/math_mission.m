%[text] # Estimate and mission: what the controllers know and what they should do
%[text] The estimator turns the truth into the signals that the controllers read. The sequencer, the takeoff ramp and the land detector decide where to fly and when to arm and disarm.
%[text] Every section has the same four parts: the equations, the lines of `src/` that compute them, the parameters, and a run of the same functions with a plot. The values come from `config/` when you run the page.
[p, k] = home_setup();
%%
%[text] %[text:anchor:estimator] ## Estimator
%[text] There is no sensor model yet, so the estimate is the truth, with two exceptions: the acceleration is changed to what an accelerometer would feel, and the gyro signals can pass the filters of PX4. Block: `flight_stack/estimator/estimator`, function: [truthToEstimate.m](../../src/+estimator/truthToEstimate.m).
%[text] ### Specific force
%[text] An accelerometer does not feel gravity. In hover it shows one g upwards, in free fall it shows zero:
%[text]{"align":"center"} $ \\vec{f} = R(q)^T\\,(\\vec{a} - g\\,\\hat{e}\_3) $
%[text] ```matlabCodeExample
%[text] % src/+estimator/truthToEstimate.m
%[text] f = frames.rotateWorldToBody(att.q(:), aWorld - gz);
%[text] ```
%[text] ### Low-pass on the body rates
%[text] A second-order Butterworth filter with the cutoff $ f\_c $ at the sample time $ \\Delta t $. $ d $ is the inner signal of the filter, with its values one and two steps ago:
%[text]{"align":"center"} $ \\Omega = \\tan(\\pi f\_c \\Delta t), \\qquad c = 1 + \\sqrt{2}\\,\\Omega + \\Omega^2 $
%[text]{"align":"center"} $ b\_0 = b\_2 = \\frac{\\Omega^2}{c}, \\qquad b\_1 = 2 b\_0, \\qquad a\_1 = \\frac{2(\\Omega^2 - 1)}{c}, \\qquad a\_2 = \\frac{1 - \\sqrt{2}\\,\\Omega + \\Omega^2}{c} $
%[text]{"align":"center"} $ d\_n = \\omega\_n - a\_1 d\_{n-1} - a\_2 d\_{n-2}, \\qquad \\hat{\\omega}\_n = b\_0 d\_n + b\_1 d\_{n-1} + b\_2 d\_{n-2} $
%[text] ```matlabCodeExample
%[text] % src/+estimator/truthToEstimate.m
%[text] d0 = rates - s.rate_d1 * a(1) - s.rate_d2 * a(2);
%[text] rates = d0 * b(1) + s.rate_d1 * b(2) + s.rate_d2 * b(3);
%[text] % ...
%[text] ohm = tan(pi / (fs / fc));
%[text] c = 1 + 2 * cos(pi / 4) * ohm + ohm * ohm;
%[text] b0 = ohm * ohm / c;
%[text] b = [b0; 2 * b0; b0];
%[text] a = [2 * (ohm * ohm - 1) / c; (1 - 2 * cos(pi / 4) * ohm + ohm * ohm) / c];
%[text] ```
%[text] ### Low-pass on the angular acceleration
%[text] A first-order filter with the cutoff $ f\_d $:
%[text]{"align":"center"} $ \\hat{\\alpha}^{+} = \\hat{\\alpha} + \\beta\\,(\\dot{\\omega} - \\hat{\\alpha}), \\qquad \\beta = \\frac{\\Delta t}{\\frac{1}{2\\pi f\_d} + \\Delta t} $
%[text] ```matlabCodeExample
%[text] % src/+estimator/truthToEstimate.m
%[text] s.accel = s.accel + alpha * (rateDerivative - s.accel);
%[text] % ...
%[text] alpha = (1 / fs) / (1 / (2 * pi * cutoff) + 1 / fs);
%[text] ```
%[text] ### Symbols
%[text:table]
%[text] | Symbol | Meaning | Unit | Parameter |
%[text] | --- | --- | --- | --- |
%[text] | $ f\_c $ | cutoff of the rate filter | Hz | `IMU_GYRO_CUTOFF` |
%[text] | $ f\_d $ | cutoff of the acceleration filter | Hz | `IMU_DGYRO_CUTOFF` |
%[text] | | filters on or off | | `gyro_filter_on` |
%[text:table]
home_values(p, k, ["k.gains.IMU_GYRO_CUTOFF" "k.gains.IMU_DGYRO_CUTOFF" "p.gyro_filter_on" "p.dt1"])
%[text] ### Run it: the delay of the two filters
%[text] The roll rate and the roll acceleration jump from zero to one at the same moment, with the filters switched on.
filters = models.estimatorParams(true, p.vehicle.gravity_m_s2, k.gains);
t = -0.01:p.dt1:0.05;
s = estimator.truthToEstimateInit(filters);
[rate, acceleration] = deal(zeros(size(t)));
for n = 1:numel(t)
    x = [zeros(6, 1); 1; zeros(3, 1); double(t(n) >= 0); 0; 0];
    dx = [zeros(10, 1); double(t(n) >= 0); 0; 0];
    [est, s] = estimator.truthToEstimate(plant.truthTopics(x, dx, t(n) - t(1)), s, filters, p.dt1);
    rate(n) = est.vehicle_angular_velocity.xyz(1);
    acceleration(n) = est.vehicle_angular_velocity.xyz_derivative(1);
end
plot(1000 * t, double(t >= 0), "k--", 1000 * t, rate, 1000 * t, acceleration, LineWidth=1.5)
xlabel("Time after the jump (ms)")
ylabel("Signal (1)")
legend("Truth", "Rate", "Angular acceleration", Location="southeast")
grid on
%[text] **What the plot shows.** The filters remove noise but cost time. This delay is what limits the gains of the rate controller.
%%
%[text] %[text:anchor:sequencer] ## Flight sequencer
%[text] The flight is a list of phases with an end time. Block: `flight_stack/mode_and_mission/flight_sequencer`, function: [flightSequencer.m](../../src/+ctrl/flightSequencer.m).
%[text] The first estimate gives the home position. In the phase $ i $ the setpoint is home plus an offset, held until the phase ends:
%[text]{"align":"center"} $ \\vec{p}\_{sp} = \\vec{p}\_{home} + \\Delta\\vec{p}\_i, \\qquad i = 1 + \\#\\{j : t \\ge t\_{end,j}\\} $
%[text] After the last phase the vehicle lands: the horizontal position stays, the height has no setpoint, and the vertical speed is $ v\_{land} $. The motors are armed once, at the arming time. They are disarmed when the vehicle has flown and the land detector has reported landed for the time $ t\_{disarm} $.
%[text] ```matlabCodeExample
%[text] % src/+ctrl/flightSequencer.m
%[text] phase = 1 + sum(now >= util.timeSToUs(sc.phase_end_s));
%[text] position = s.home + sc.offset_m(:, min(phase, 3));
%[text] velocity = NaN(3, 1);
%[text] if phase == 4
%[text]     position(3) = NaN;
%[text]     velocity(3) = sc.land_speed_m_s;
%[text] end
%[text] ```
%[text] Cases without a sequence start in the air. Their setpoints for position or attitude (block `flight_stack/attitude_loop/attitude_timeline`) come from a table over time, and each value holds until the next one ([airTrajectory.m](../../src/+models/airTrajectory.m), [airAttitude.m](../../src/+models/airAttitude.m)).
home_values(p, k, ["k.flight_sequence.arm_time_s" "k.flight_sequence.phase_end_s" "k.flight_sequence.offset_m" "k.flight_sequence.land_speed_m_s" "k.gains.COM_DISARM_LAND"])
%%
%[text] %[text:anchor:takeoff] ## Takeoff ramp
%[text] The motors should not jump to full thrust. This block opens the limit on the climb speed step by step. Block: `flight_stack/position_loop/takeoff`, function: [takeoffStep.m](../../src/+ctrl/takeoffStep.m).
%[text] ### States
%[text] 1. Disarmed.
%[text] 2. Spool-up: armed, the motors idle for the time $ t\_{spool} $.
%[text] 3. Ready: waits for a setpoint above the vehicle.
%[text] 4. Ramp: the limit opens during the time $ t\_{ramp} $.
%[text] 5. Flight. After a landing the state goes back to ready. \
%[text] ### Equations
%[text] The limit $ v\_{up} $ starts at the value that makes the velocity controller ask for no thrust at all, and then rises in a straight line to its normal value:
%[text]{"align":"center"} $ v\_{init} = -\\frac{g}{P\_z}, \\qquad v\_{up} = v\_{init} + s\\,(v\_{up,max} - v\_{init}), \\qquad s^{+} = s + \\frac{\\Delta t}{t\_{ramp}} $
%[text] ```matlabCodeExample
%[text] % src/+ctrl/takeoffStep.m
%[text] s.progress = s.progress + dt / rampTime;
%[text] % ...
%[text] speed_up = vzInit + s.progress * (speedMax - vzInit);
%[text] ```
home_values(p, k, "k.gains." + ["COM_SPOOLUP_TIME" "MPC_TKO_RAMP_T" "MPC_Z_VEL_MAX_UP" "MPC_Z_VEL_P_ACC"])
%[text] ### Run it: from arming to flight
t = 0:p.dt3:6;
armed = t >= 0.5;
s = ctrl.takeoffStepInit(k.gains, false);
x = [zeros(6, 1); 1; zeros(6, 1)];
target = struct("timestamp", uint64(0), "position", [0; 0; -1], "velocity", NaN(3, 1), "acceleration", NaN(3, 1), "yaw", 0, "yawspeed", NaN);
[state, limit] = deal(zeros(size(t)));
for n = 1:numel(t)
    lpos = plant.truthBuses(plant.truthTopics(x, zeros(13, 1), t(n)));
    [status, limit(n), s] = ctrl.takeoffStep(armed(n), false, target, lpos, s, k.gains, p.dt3);
    state(n) = status.takeoff_state;
end
tiledlayout(2, 1, TileSpacing="compact")
nexttile
stairs(t, state, LineWidth=1.5)
yticks(1:5)
yticklabels(["Disarmed" "Spool-up" "Ready" "Ramp" "Flight"])
ylim([0.5 5.5])
grid on
nexttile
plot(t, limit, LineWidth=1.5)
xlabel("Time (s)")
ylabel("Limit on climb speed (m/s)")
grid on
%[text] **What the plot shows.** While the limit is negative the controller wants to go down, so the thrust stays low. The vehicle leaves the ground during the ramp, soon after the limit passes zero.
%%
%[text] %[text:anchor:land_detector] ## Land detector
%[text] Three states build on each other: ground contact, maybe landed, landed. Each needs its condition for a third of a second before it becomes true, and falls back at once. Block: `flight_stack/mode_and_mission/land_detector`, function: [landDetector.m](../../src/+ctrl/landDetector.m).
%[text] ### Conditions
%[text] With the throttle $ T $, the hover thrust $ T\_h $ and the least thrust $ T\_{min} $:
%[text]{"align":"center"} $ v\_{lim} = \\min\\left(v\_{LND},\\; \\frac{\\min(v\_{crawl},\\; v\_{land})}{c\_v}\\right), \\qquad T\_{low} = T\_{min} + c\_T\\,(T\_h - T\_{min}) $
%[text] - **Ground contact:** a descent is asked for, $ T \\le T\_{low} $, and the vehicle moves neither up or down ($ \\left\\|v\_z\\right\\| \< v\_{lim} $) nor sideways.
%[text] - **Maybe landed:** ground contact, the throttle is almost at its minimum, no rotation in roll and pitch, and no free fall. Free fall means that the specific force stays close to zero for a short time.
%[text] - **Landed:** maybe landed has held for the same time. \
%[text] A disarmed vehicle counts as landed. Once landed, the limits for vertical speed and rotation are wider, so a small shake does not end the state.
%[text] ```matlabCodeExample
%[text] % src/+ctrl/landDetector.m
%[text] low = throttle <= g.thr_min + (hover - g.thr_min) * share;
%[text] descend = isfinite(traj_sp.velocity(3)) && traj_sp.velocity(3) >= 1.1 * g.z_vel_max;
%[text] % ...
%[text] s.ground_contact = hysteresisStep(s.ground_contact, ~armed || (contact && ~horizontal && ~vertical), now);
%[text]
%[text] minimum = throttle <= g.thr_min + (hover - g.thr_min) * 0.1;
%[text] % ...
%[text] s.maybe_landed = hysteresisStep(s.maybe_landed, ...
%[text]     ~armed || (minimum && ~s.freefall.state && ~rotation && supported), now);
%[text] s.landed = hysteresisStep(s.landed, ~armed || s.maybe_landed.state, now);
%[text] ```
home_values(p, k, "k.gains." + ["LNDMC_Z_VEL_MAX" "LNDMC_XY_VEL_MAX" "LNDMC_ROT_MAX" "MPC_LAND_SPEED" "MPC_THR_MIN" "MPC_THR_HOVER"])
%[text] ### Run it: a touchdown
%[text] The vehicle descends at the landing speed, touches the ground after half a second, and the controller then lowers the thrust.
touchdown = 0.5;
t = 0:p.dt3:2.5;
s = ctrl.landDetectorInit(k.gains, true);
target.position(3) = NaN;
target.velocity(3) = k.flight_sequence.land_speed_m_s;
flags = zeros(3, numel(t));
throttle = k.gains.MPC_THR_MIN + (k.gains.MPC_THR_HOVER - k.gains.MPC_THR_MIN) * exp(-max(0, t - touchdown) / 0.1);
for n = 1:numel(t)
    x = [zeros(5, 1); k.flight_sequence.land_speed_m_s * (t(n) < touchdown); 1; zeros(6, 1)];
    est = estimator.truthToEstimate(plant.truthTopics(x, zeros(13, 1), t(n)), estimator.truthToEstimateInit(filters), filters, p.dt3);
    thrust = struct("timestamp", uint64(0), "timestamp_sample", uint64(0), "xyz", [0; 0; -throttle(n)]);
    [land, s] = ctrl.landDetector(est.vehicle_local_position, est.vehicle_angular_velocity, est.vehicle_acceleration, thrust, target, true, NaN, s, k.gains);
    flags(:, n) = [land.ground_contact; land.maybe_landed; land.landed];
end
tiledlayout(2, 1, TileSpacing="compact")
nexttile
plot(t, throttle, LineWidth=1.5)
ylabel("Throttle (1)")
grid on
nexttile
stairs(t, (flags + [0; 1.5; 3])', LineWidth=1.5)
yticks([0.5 2 3.5])
yticklabels(["Ground contact" "Maybe landed" "Landed"])
xlabel("Time (s)")
grid on
%[text] **What the plot shows.** The three states follow one after the other, so the vehicle counts as landed about one second after the touchdown. The motors stop later, after the disarm time.

%[appendix]{"version":"1.0"}
%---
%[metadata:view]
%   data: {"layout":"inline"}
%---
