%[text] # Controllers: from the position setpoint to the torque setpoint
%[text] Three loops in a cascade, after PX4 v1.18.0. Each loop hands its output to the next, faster one: position control gives an attitude and a thrust, attitude control gives body rates, rate control gives a torque.
%[text] Every section has the same four parts: the equations, the lines of `src/` that compute them, the parameters, and a run of the same functions with a plot. The values come from `config/` when you run the page. A small plus marks the value after the step, $ \\circ $ is the product per axis, NED and FRD are the frames of ADR-0001.
[p, k] = home_setup();
%%
%[text] %[text:anchor:position_control] ## Position control
%[text] A proportional loop on the position gives a velocity setpoint, a PID loop on the velocity gives an acceleration, and the acceleration gives a thrust vector. Block: `flight_stack/position_loop/mc_pos_control`, function: [positionControl.m](../../src/+ctrl/positionControl.m).
%[text] ### Step 1: position error to velocity setpoint
%[text]{"align":"center"} $ \\vec{v}\_p = \\vec{K}\_p \\circ (\\vec{p}\_{sp} - \\vec{p}), \\qquad \\vec{v}\_{sp} = \\vec{v}\_{ff} + \\vec{v}\_p $
%[text] A setpoint that is not given (NaN) is left out of the sum. The horizontal speed is limited to $ v\_{xy,max} $, and the part $ \\vec{v}\_p $ that comes from the position error is kept first. When the sum is too long, only as much of the feed-forward (direction $ \\hat{u} = \\vec{v}\_{ff}/\\left\\|\\vec{v}\_{ff}\\right\\| $) is added as the limit allows:
%[text]{"align":"center"} $ \\vec{v}\_{sp,xy} = \\vec{v}\_p + \\hat{u}\\left(-m + \\sqrt{m^2 - \\left\\|\\vec{v}\_p\\right\\|^2 + v\_{xy,max}^2}\\right), \\qquad m = \\hat{u} \\cdot \\vec{v}\_p $
%[text] When $ \\vec{v}\_p $ alone is already too long, it is shortened to the limit. The vertical speed lies between $ -v\_{up} $ and $ v\_{dn} $; $ v\_{up} $ comes from the takeoff ramp.
%[text] ```matlabCodeExample
%[text] % src/+ctrl/positionControl.m
%[text] velPos = (sp.pos - x.pos) .* g.pos_p;
%[text] vel = addIfNotNan(sp.vel, velPos);
%[text] velPos(~isfinite(velPos)) = 0;
%[text] vel(1:2) = constrainXY(velPos(1:2), vel(1:2) - velPos(1:2), lim.vel_xy);
%[text] vel(3) = pxConstrain(vel(3), -lim.vel_up, lim.vel_dn);
%[text] ```
%[text] ### Step 2: velocity error to acceleration setpoint
%[text] The derivative is the filtered rate of change of the measured velocity, with the time constant $ \\tau\_d = 1/(2\\pi f\_d) $:
%[text]{"align":"center"} $ \\vec{a}\_f^{+} = \\vec{a}\_f + \\frac{\\Delta t}{\\Delta t + \\tau\_d}\\left(\\frac{\\vec{v} - \\vec{v}\_{prev}}{\\Delta t} - \\vec{a}\_f\\right) $
%[text]{"align":"center"} $ \\vec{e} = \\vec{v}\_{sp} - \\vec{v}, \\qquad \\vec{a}\_{sp} = \\vec{a}\_{ff} + \\vec{P} \\circ \\vec{e} + \\vec{i} - \\vec{D} \\circ \\vec{a}\_f^{+}, \\qquad -g \\le i\_z \\le g $
%[text] ```matlabCodeExample
%[text] % src/+ctrl/positionControl.m
%[text] velInt(3) = pxConstrain(velInt(3), -gravity, gravity);
%[text] err = vel - x.vel;
%[text] acc = addIfNotNan(sp.acc, err .* g.vel_p + velInt - x.vel_dot .* g.vel_d);
%[text] ```
%[text] ### Step 3: acceleration to thrust vector
%[text] The body z axis (down) points against the wanted acceleration. The vertical acceleration does not change its direction, which is the PX4 default (`MPC_ACC_DECOUPLE`):
%[text]{"align":"center"} $ \\hat{b}\_z = \\frac{(-a\_x,\\; -a\_y,\\; g)}{\\left\\|(-a\_x,\\; -a\_y,\\; g)\\right\\|} $
%[text] The tilt $ \\theta $ of this axis is cut at $ \\theta\_{max} $; $ \\hat{n} $ is the horizontal direction of $ \\hat{b}\_z $ and $ \\hat{e}\_3 $ is down. The limit itself moves slowly from its value on the ground to its value in flight.
%[text]{"align":"center"} $ \\hat{b}\_z \\leftarrow \\cos\\theta\\,\\hat{e}\_3 + \\sin\\theta\\,\\hat{n}, \\qquad \\theta = \\min\\left(\\arccos(\\hat{b}\_z \\cdot \\hat{e}\_3),\\; \\theta\_{max}\\right) $
%[text] The hover thrust $ T\_h $ turns the acceleration into a normalised thrust, and the thrust along the tilted axis is raised so that its vertical part stays the wanted one:
%[text]{"align":"center"} $ T\_z = T\_h\\left(\\frac{a\_z}{g} - 1\\right), \\qquad \\vec{T} = \\hat{b}\_z\\,\\min\\left(\\frac{T\_z}{\\hat{b}\_z \\cdot \\hat{e}\_3},\\; -T\_{min}\\right) $
%[text] ```matlabCodeExample
%[text] % src/+ctrl/positionControl.m
%[text] bodyZ = [-acc(1); -acc(2); -specificForceZ];
%[text] bodyZ = limitTilt(bodyZ / vecNorm(bodyZ), lim.tilt);
%[text] thrustNedZ = acc(3) * (hover / gravity) - hover;
%[text] collective = pxMin(thrustNedZ / bodyZ(3), -lim.thr_min);
%[text] thr = bodyZ * collective;
%[text] ```
%[text] ### Step 4: thrust limit, height first
%[text] The vertical thrust has priority, but it leaves a margin $ T\_m $ for the horizontal part. The horizontal part gets what remains:
%[text]{"align":"center"} $ T\_z \\leftarrow \\max\\left(T\_z,\\; -\\sqrt{T\_{max}^2 - \\min(\\left\\|\\vec{T}\_{xy}\\right\\|, T\_m)^2}\\right), \\qquad \\left\\|\\vec{T}\_{xy}\\right\\| \\le \\sqrt{T\_{max}^2 - T\_z^2} $
%[text] ```matlabCodeExample
%[text] % src/+ctrl/positionControl.m
%[text] allocatedXy = pxMin(normXy, g.xy_margin);
%[text] thr(3) = pxMax(thr(3), -sqrt(maxSquared - allocatedXy ^ 2));
%[text] restSquared = maxSquared - thr(3) ^ 2;
%[text] ```
%[text] ### Step 5: integrator with anti-windup
%[text] Vertical: the error counts as zero when the thrust is at a limit and the error pushes further into it. Horizontal: when the thrust gives less acceleration than wanted, the error is reduced by the missing part.
%[text]{"align":"center"} $ \\vec{a}\_{out} = \\frac{g}{T\_h}\\,\\vec{T}\_{xy}, \\qquad \\vec{e}\_{xy} \\leftarrow \\vec{e}\_{xy} - \\frac{2}{P\_{xy}}\\left(\\vec{a}\_{sp,xy} - \\vec{a}\_{out}\\right) \\quad (\\left\\|\\vec{a}\_{sp,xy}\\right\\| > \\left\\|\\vec{a}\_{out}\\right\\|) $
%[text]{"align":"center"} $ \\vec{i}^{+} = \\vec{i} + \\vec{I} \\circ \\vec{e}\\,\\Delta t $
%[text] ```matlabCodeExample
%[text] % src/+ctrl/positionControl.m
%[text] if (thr(3) >= -lim.thr_min && err(3) >= 0) || (thr(3) <= -lim.thr_max && err(3) <= 0)
%[text]     err(3) = 0;
%[text] end
%[text] % ...
%[text] produced = thr(1:2) * (gravity / hover);
%[text] if sum(acc(1:2) .^ 2) > sum(produced .^ 2)
%[text]     err(1:2) = err(1:2) - (2 / g.vel_p(1)) * (acc(1:2) - produced);
%[text] end
%[text] err(~isfinite(err)) = 0;
%[text] velInt = velInt + err .* g.vel_i * dt;
%[text] ```
%[text] ### Special cases
%[text] - Before the takeoff ramp and on ground contact in flight, the acceleration setpoint is a large downward value and the integrator is zero, so the motors get no more than the minimum thrust.
%[text] - During a descent at a set speed the measured vertical speed is a blend $ w\\,\\dot{z} + (1 - w)\\,v\_z $ with $ w = \\min(\\left\\|v\_{z,sp}\\right\\|/v\_{land},\\; 1) $.
%[text] - When the hover thrust estimate changes, the integrator takes the difference, so the thrust does not jump: $ i\_z \\leftarrow i\_z + (a\_z - g)\\,T\_{h,old}/T\_{h,new} + g - a\_z $.
%[text] - An input that cannot be used gives the PX4 failsafe setpoint: stop, or descend when the velocity is unknown. \
%[text] ### Symbols
%[text:table]
%[text] | Symbol | Meaning | Unit | Parameter |
%[text] | --- | --- | --- | --- |
%[text] | $ \\vec{K}\_p $ | position gain, horizontal and vertical | 1/s | `MPC_XY_P`, `MPC_Z_P` |
%[text] | $ \\vec{P} $ | velocity gain | 1/s | `MPC_XY_VEL_P_ACC`, `MPC_Z_VEL_P_ACC` |
%[text] | $ \\vec{I} $ | integral gain | 1/s² | `MPC_XY_VEL_I_ACC`, `MPC_Z_VEL_I_ACC` |
%[text] | $ \\vec{D} $ | derivative gain | 1 | `MPC_XY_VEL_D_ACC`, `MPC_Z_VEL_D_ACC` |
%[text] | $ f\_d $ | cutoff of the derivative filter | Hz | `MPC_VELD_LP` |
%[text] | $ v\_{xy,max} $, $ v\_{up} $, $ v\_{dn} $ | speed limits | m/s | `MPC_XY_VEL_MAX`, `MPC_Z_VEL_MAX_UP`, `MPC_Z_VEL_MAX_DN` |
%[text] | $ \\theta\_{max} $ | tilt limit in flight, on the ground | deg | `MPC_TILTMAX_AIR`, `MPC_TILTMAX_LND` |
%[text] | $ T\_h $ | hover thrust, normalised | 1 | `MPC_THR_HOVER` |
%[text] | $ T\_{min} $, $ T\_{max} $, $ T\_m $ | thrust limits, horizontal margin | 1 | `MPC_THR_MIN`, `MPC_THR_MAX`, `MPC_THR_XY_MARG` |
%[text] | $ g $ | gravity constant of PX4 (in the code) | m/s² | |
%[text:table]
home_values(p, k, "k.gains." + ["MPC_XY_P" "MPC_Z_P" "MPC_XY_VEL_P_ACC" "MPC_Z_VEL_P_ACC" "MPC_XY_VEL_I_ACC" "MPC_Z_VEL_I_ACC" "MPC_XY_VEL_D_ACC" "MPC_Z_VEL_D_ACC" "MPC_VELD_LP" "MPC_XY_VEL_MAX" "MPC_Z_VEL_MAX_UP" "MPC_Z_VEL_MAX_DN" "MPC_TILTMAX_AIR" "MPC_TILTMAX_LND" "MPC_THR_HOVER" "MPC_THR_MIN" "MPC_THR_MAX" "MPC_THR_XY_MARG"])
%[text] ### Run it: a step to the north
%[text] The controller flies a point mass that takes the attitude and thrust setpoint at once, so the plot shows this loop alone. Try a larger `distance` to see the limits work.
distance = 2;
t = 0:p.dt3:8;
x = [zeros(6, 1); 1; zeros(6, 1)];
s = ctrl.positionControlInit(k.gains, true);
target = struct("timestamp", uint64(0), "position", [distance; 0; 0], "velocity", NaN(3, 1), "acceleration", NaN(3, 1), "yaw", 0, "yawspeed", NaN);
[north, speed, speedSetpoint, tilt] = deal(zeros(size(t)));
for n = 1:numel(t)
    lpos = plant.truthBuses(plant.truthTopics(x, zeros(13, 1), t(n)));
    [att, sp, ~, s] = ctrl.positionControl(lpos, target, uint8(5), Inf, false, NaN, s, k.gains, p.dt3);
    angles = frames.quatToEuler(att.q_d);
    [north(n), speed(n), speedSetpoint(n), tilt(n)] = deal(x(1), x(4), sp.vx, frames.radToDeg(angles(2)));
    g = p.vehicle.gravity_m_s2;
    a = [0; 0; g] + frames.rotateBodyToWorld(att.q_d, att.thrust_body) * g / k.gains.MPC_THR_HOVER;
    x(1:6) = x(1:6) + p.dt3 * [x(4:6) + p.dt3 / 2 * a; a];
end
tiledlayout(3, 1, TileSpacing="compact")
nexttile
plot(t, distance * ones(size(t)), "k--", t, north, LineWidth=1.5)
ylabel("North (m)")
legend("Setpoint", "Vehicle", Location="southeast")
grid on
nexttile
plot(t, speedSetpoint, "k--", t, speed, LineWidth=1.5)
ylabel("Speed (m/s)")
grid on
nexttile
plot(t, tilt, LineWidth=1.5)
xlabel("Time (s)")
ylabel("Pitch setpoint (deg)")
grid on
%[text] **What the plot shows.** The velocity setpoint starts at the position gain times the distance and falls as the vehicle comes closer. The nose goes down (negative pitch) to accelerate and up to brake.
%%
%[text] %[text:anchor:thrust_to_attitude] ## Thrust vector to attitude
%[text] The thrust vector fixes where the body z axis points, the yaw setpoint fixes the rotation about it. This is the last step of the position control block. Function: [thrustToAttitude.m](../../src/+ctrl/thrustToAttitude.m), with the rotation in [quatFromBodyZYaw.m](../../src/+frames/quatFromBodyZYaw.m).
%[text] ### Equations
%[text]{"align":"center"} $ \\hat{z}\_b = -\\frac{\\vec{T}}{\\left\\|\\vec{T}\\right\\|}, \\qquad \\hat{y}\_c = (-\\sin\\psi\_{sp},\\; \\cos\\psi\_{sp},\\; 0) $
%[text]{"align":"center"} $ \\hat{x}\_b = \\frac{\\hat{y}\_c \\times \\hat{z}\_b}{\\left\\|\\hat{y}\_c \\times \\hat{z}\_b\\right\\|}, \\qquad \\hat{y}\_b = \\hat{z}\_b \\times \\hat{x}\_b $
%[text] The three axes are the columns of the rotation matrix, and $ q\_d $ is its quaternion. The thrust in the body frame is the length of the vector along the negative z axis: $ \\vec{T}\_b = (0,\\; 0,\\; -\\left\\|\\vec{T}\\right\\|) $.
%[text] ```matlabCodeExample
%[text] % src/+ctrl/thrustToAttitude.m
%[text] q_d = frames.quatFromBodyZYaw(-thr_sp, yaw_sp);
%[text] thrust_body = [0; 0; -vecNorm(thr_sp)];
%[text] ```
%[text] ```matlabCodeExample
%[text] % src/+frames/quatFromBodyZYaw.m
%[text] z = z / norm(z);
%[text] x = cross([-sin(yaw); cos(yaw); 0], z);
%[text] if z(3) < 0
%[text]     x = -x;
%[text] end
%[text] if abs(z(3)) < 1e-6
%[text]     x = [0; 0; 1];
%[text] end
%[text] x = x / norm(x);
%[text] q = frames.dcmToQuat([x, cross(z, x), z]);
%[text] ```
%[text] The first test keeps the nose in front when the vehicle is upside down, the second one covers a horizontal thrust axis.
%[text] ### Run it: pitch against the horizontal thrust
%[text] The vertical thrust stays at the hover thrust, the horizontal part grows to the north.
hover = k.gains.MPC_THR_HOVER;
horizontal = linspace(0, hover, 50);
[pitch, total] = deal(zeros(size(horizontal)));
for n = 1:numel(horizontal)
    [q, thrust] = ctrl.thrustToAttitude([horizontal(n); 0; -hover], 0);
    angles = frames.quatToEuler(q);
    pitch(n) = frames.radToDeg(angles(2));
    total(n) = -thrust(3);
end
tiledlayout(1, 2, TileSpacing="compact")
nexttile
plot(horizontal, pitch, LineWidth=1.5)
xlabel("Thrust to the north (1)")
ylabel("Pitch (deg)")
grid on
nexttile
plot(horizontal, total, LineWidth=1.5)
xlabel("Thrust to the north (1)")
ylabel("Collective thrust (1)")
grid on
%[text] **What the plot shows.** A push to the north needs the nose down and more collective thrust, because the vertical part must still carry the weight.
%%
%[text] %[text:anchor:attitude_control] ## Attitude control
%[text] A proportional law on the quaternion error gives the body rates. Tilt comes first: the thrust direction matters more than the heading. Block: `flight_stack/attitude_loop/mc_att_control`, function: [attitudeControl.m](../../src/+ctrl/attitudeControl.m).
%[text] In this section $ \\mathrm{Im} $ is the vector part of a quaternion, $ \\mathrm{canon} $ picks the sign of $ q $ and $ -q $ that gives the short way round, $ R(q) $ is the rotation matrix, and $ \\hat{e}\_3 $ is the z axis.
%[text] ### Step 1: the reference model smooths the setpoint
%[text] The setpoint $ q\_{sp} $ passes a critically damped second-order model with the frequency $ \\omega\_n $. Its state is the reference attitude $ q\_{ref} $ and the rate $ \\vec{\\omega}\_c $. The step is exact for a constant setpoint:
%[text]{"align":"center"} $ \\vec{e} = 2\\,\\mathrm{Im}\\left(\\mathrm{canon}(q\_{ref}^{-1} \\otimes q\_{sp})\\right), \\qquad \\vec{\\omega}\_{ff} = R(q\_{ref})^{T}\\,\\hat{e}\_3\\,\\dot{\\psi}\_{sp} $
%[text]{"align":"center"} $ a = (1 + \\omega\_n \\Delta t)\\,e^{-\\omega\_n \\Delta t}, \\qquad b = \\Delta t\\,e^{-\\omega\_n \\Delta t} $
%[text]{"align":"center"} $ \\Delta\\vec{\\phi} = (1 - a)\\,\\vec{e} + b\\,\\vec{\\omega}\_c + \\vec{\\omega}\_{ff}\\,\\Delta t, \\qquad q\_{ref}^{+} = q\_{ref} \\otimes q(\\Delta\\vec{\\phi}) $
%[text]{"align":"center"} $ \\vec{\\omega}\_c^{+} = \\omega\_n^2\\,b\\,\\vec{e} + (1 - \\omega\_n \\Delta t)\\,e^{-\\omega\_n \\Delta t}\\,\\vec{\\omega}\_c $
%[text] Here $ q(\\Delta\\vec{\\phi}) = \\left(\\cos\\frac{\\phi}{2},\\; \\frac{\\Delta\\vec{\\phi}}{\\phi}\\sin\\frac{\\phi}{2}\\right) $ with $ \\phi = \\left\\|\\Delta\\vec{\\phi}\\right\\| $. With a yaw rate command, the part of $ \\vec{\\omega}\_c $ about the vertical axis is removed, so yaw is not counted twice. The first valid setpoint sets $ q\_{ref} = q\_{sp} $.
%[text] ```matlabCodeExample
%[text] % src/+ctrl/attitudeControl.m
%[text] a = (1 + wdt) * emt;
%[text] b = dt * emt;
%[text] gamma = kq * dt * emt;
%[text] delta = (1 - wdt) * emt;
%[text] deltaPhi = (1 - a) * e + b * s.omega_correction + omegaCommand * dt;
%[text] s.omega_correction = gamma * e + delta * s.omega_correction;
%[text] ```
%[text] ### Step 2: tilt first, yaw with a weight
%[text] $ q\_{tilt} $ is the shortest rotation that brings the thrust axis of the vehicle onto the one of the reference. What remains is a pure yaw rotation $ q\_{\\psi} $, and only the part $ w $ of it is asked for:
%[text]{"align":"center"} $ q\_{red} = q\_{tilt} \\otimes q, \\qquad q\_{\\psi} = \\mathrm{canon}(q\_{red}^{-1} \\otimes q\_{ref}) $
%[text]{"align":"center"} $ q\_d = q\_{red} \\otimes \\left(\\cos(w \\arccos q\_{\\psi,w}),\\; 0,\\; 0,\\; \\sin(w \\arcsin q\_{\\psi,z})\\right) $
%[text] The shortest rotation from a unit vector $ \\hat{s} $ to $ \\hat{d} $ is the normalised quaternion $ (1 + \\hat{s} \\cdot \\hat{d},\\; \\hat{s} \\times \\hat{d}) $, see [quatFromTwoVectors.m](../../src/+frames/quatFromTwoVectors.m). When the two axes are almost opposite, $ q\_{red} = q\_{ref} $.
%[text] ```matlabCodeExample
%[text] % src/+ctrl/attitudeControl.m
%[text] qdRed = frames.quatFromTwoVectors(eZ, eZd);
%[text] if abs(qdRed(2)) > 1 - 1e-5 || abs(qdRed(3)) > 1 - 1e-5
%[text]     qdRed = qd;
%[text] else
%[text]     qdRed = frames.quatMultiply(qdRed, q);
%[text] end
%[text] qdDyaw = frames.quatCanonical(frames.quatMultiply(frames.quatConjugate(qdRed), qd));
%[text] qd = frames.quatMultiply(qdRed, frames.quatScaleYaw(qdDyaw, g.yaw_w));
%[text] ```
%[text] ### Step 3: error to body rates
%[text] The error is twice the vector part, close to the angle for small errors. The yaw gain is divided by the weight, so small yaw errors keep their full gain: $ \\vec{P} = (P\_x,\\; P\_y,\\; P\_z/w) $.
%[text]{"align":"center"} $ \\vec{e}\_q = 2\\,\\mathrm{Im}\\left(\\mathrm{canon}(q^{-1} \\otimes q\_d)\\right) $
%[text]{"align":"center"} $ \\vec{\\omega}\_{sp} = \\vec{P} \\circ \\vec{e}\_q + R\_{r}\\,\\vec{\\omega}\_{ff} + \\mathrm{clamp}\\left(K\_{ff}\\,R\_{r}\\,\\vec{\\omega}\_c,\\; \\pm\\omega\_{ff,max}\\right), \\qquad R\_{r} = R(q^{-1} \\otimes q\_{ref}) $
%[text] At the end each rate is limited to $ \\pm\\omega\_{max} $ of its axis.
%[text] ```matlabCodeExample
%[text] % src/+ctrl/attitudeControl.m
%[text] qe = frames.quatCanonical(frames.quatMultiply(frames.quatConjugate(q), qd));
%[text] eq = 2 * qe(2:4);
%[text] rates_sp = eq .* g.gain;
%[text]
%[text] qRel = frames.quatMultiply(frames.quatConjugate(q), s.q_ref);
%[text] rates_sp = rates_sp + frames.rotateBodyToWorld(qRel, s.omega_command);
%[text] omegaFf = g.ff_gain * frames.rotateBodyToWorld(qRel, s.omega_correction);
%[text] if g.ff_max > 0
%[text]     omegaFf = min(max(omegaFf, -g.ff_max), g.ff_max);
%[text] end
%[text] rates_sp = rates_sp + omegaFf;
%[text] rates_sp = min(max(rates_sp, -g.rate_limit), g.rate_limit);
%[text] ```
%[text] ### Symbols
%[text:table]
%[text] | Symbol | Meaning | Unit | Parameter |
%[text] | --- | --- | --- | --- |
%[text] | $ P\_x $, $ P\_y $, $ P\_z $ | attitude gain, roll, pitch, yaw | 1/s | `MC_ROLL_P`, `MC_PITCH_P`, `MC_YAW_P` |
%[text] | $ w $ | yaw weight | 1 | `MC_YAW_WEIGHT` |
%[text] | $ \\omega\_{max} $ | rate limits, roll, pitch, yaw | deg/s | `MC_ROLLRATE_MAX`, `MC_PITCHRATE_MAX`, `MC_YAWRATE_MAX` |
%[text] | $ \\omega\_n $ | frequency of the reference model | rad/s | `MC_REF_W_N` |
%[text] | $ K\_{ff} $, $ \\omega\_{ff,max} $ | feed-forward gain and limit | 1, deg/s | `MC_REF_FF`, `MC_REF_FF_MAX` |
%[text] | $ \\dot{\\psi}\_{sp} $ | yaw rate command in the world frame | rad/s | signal |
%[text:table]
home_values(p, k, "k.gains." + ["MC_ROLL_P" "MC_PITCH_P" "MC_YAW_P" "MC_YAW_WEIGHT" "MC_ROLLRATE_MAX" "MC_PITCHRATE_MAX" "MC_YAWRATE_MAX" "MC_REF_W_N" "MC_REF_FF" "MC_REF_FF_MAX"])
%[text] ### Run it: roll and yaw step at the same time
%[text] The body follows the commanded rates at once, so the plot shows this loop alone. Both angles step by the same amount.
angle = frames.degToRad(30);
t = 0:p.dt2:2;
q = [1; 0; 0; 0];
s = ctrl.attitudeControlInit(k.gains);
[~, s] = ctrl.attitudeControl(q, q, 0, s, k.gains, p.dt2);
goal = frames.quatMultiply(frames.quatFromRotationVector([0; 0; angle]), frames.quatFromRotationVector([angle; 0; 0]));
[angles, rates] = deal(zeros(3, numel(t)));
for n = 1:numel(t)
    [rates(:, n), s] = ctrl.attitudeControl(q, goal, 0, s, k.gains, p.dt2);
    angles(:, n) = frames.radToDeg(frames.quatToEuler(q));
    q = frames.quatNormalize(frames.quatMultiply(q, frames.quatFromRotationVector(rates(:, n) * p.dt2)));
end
tiledlayout(2, 1, TileSpacing="compact")
nexttile
plot(t, frames.radToDeg(angle) * ones(size(t)), "k--", t, angles, LineWidth=1.5)
ylabel("Angle (deg)")
legend("Setpoint of roll and yaw", "Roll", "Pitch", "Yaw", Location="southeast")
grid on
nexttile
plot(t, frames.radToDeg(rates), LineWidth=1.5)
xlabel("Time (s)")
ylabel("Rate setpoint (deg/s)")
legend("Roll", "Pitch", "Yaw")
grid on
%[text] **What the plot shows.** Roll arrives before yaw, because the tilt has the higher gain and priority. The first moments are smooth: that is the reference model.
%%
%[text] %[text:anchor:rate_control] ## Rate control
%[text] A PID loop on the body rates gives a normalised torque. Block: `flight_stack/rate_loop/mc_rate_control`, function: [rateControl.m](../../src/+ctrl/rateControl.m).
%[text] ### Step 1: PID with feed-forward, per axis
%[text]{"align":"center"} $ \\vec{e} = \\vec{\\omega}\_{sp} - \\vec{\\omega}, \\qquad \\vec{\\tau} = K P\\,\\vec{e} + \\vec{i} - K D\\,\\dot{\\vec{\\omega}} + F\\,\\vec{\\omega}\_{sp} $
%[text] The derivative acts on the measured angular acceleration, not on the error, so a step of the setpoint gives no kick. The integrator value is the one before this step.
%[text] ```matlabCodeExample
%[text] % src/+ctrl/rateControl.m
%[text] e = rates_sp - rates;
%[text] torque = g.P .* e + s.rate_int - g.D .* angular_accel + g.FF .* rates_sp;
%[text] ```
%[text] ### Step 2: integrator with anti-windup
%[text] When the allocator reports that an axis is saturated upwards, only a negative error may still act, and the reverse. A large error counts less: the weight falls from one to zero at the error $ e\_0 $, a constant in the code.
%[text]{"align":"center"} $ i^{+} = \\mathrm{clamp}\\left(i + \\max\\left(0,\\; 1 - \\frac{e^2}{e\_0^2}\\right) K I\\,e\\,\\Delta t,\\; \\pm i\_{max}\\right) $
%[text] The integrator holds its value while the vehicle is landed or maybe landed, and goes to zero when it is disarmed.
%[text] ```matlabCodeExample
%[text] % src/+ctrl/rateControl.m
%[text] if sat_pos(i)
%[text]     ei = min(ei, 0);
%[text] end
%[text] if sat_neg(i)
%[text]     ei = max(ei, 0);
%[text] end
%[text] iFactor = ei / frames.degToRad(400);
%[text] iFactor = max(0, 1 - iFactor * iFactor);
%[text] next = s.rate_int(i) + iFactor * g.I(i) * ei * dt;
%[text] ```
%[text] ### Step 3: low-pass on the yaw torque
%[text]{"align":"center"} $ \\tau\_z^{+} = \\tau\_z + \\beta\\,(\\tau\_{z,PID} - \\tau\_z), \\qquad \\beta = \\frac{\\Delta t}{\\tau\_f + \\Delta t}, \\qquad \\tau\_f = \\frac{1}{2\\pi f\_c} $
%[text] ```matlabCodeExample
%[text] % src/+ctrl/rateControl.m
%[text] alpha = dt / (tauFilter + dt);
%[text] s.yaw_torque_filtered = s.yaw_torque_filtered + alpha * (torque(3) - s.yaw_torque_filtered);
%[text] torque(3) = s.yaw_torque_filtered;
%[text] ```
%[text] ### Symbols
%[text] The table names the roll parameters; pitch and yaw have the same names with `PITCH` (`PR`) and `YAW` (`YR`).
%[text:table]
%[text] | Symbol | Meaning | Unit | Parameter |
%[text] | --- | --- | --- | --- |
%[text] | $ K $ | overall gain | 1 | `MC_ROLLRATE_K` |
%[text] | $ P $ | proportional gain | s/rad | `MC_ROLLRATE_P` |
%[text] | $ I $ | integral gain | 1/rad | `MC_ROLLRATE_I` |
%[text] | $ D $ | derivative gain | s²/rad | `MC_ROLLRATE_D` |
%[text] | $ F $ | feed-forward gain | s/rad | `MC_ROLLRATE_FF` |
%[text] | $ i\_{max} $ | integrator limit | 1 | `MC_RR_INT_LIM` |
%[text] | $ f\_c $ | cutoff of the yaw torque filter | Hz | `MC_YAW_TQ_CUTOFF` |
%[text:table]
home_values(p, k, "k.gains." + ["MC_ROLLRATE_" + ["K" "P" "I" "D" "FF"], "MC_PITCHRATE_" + ["K" "P" "I" "D" "FF"], "MC_YAWRATE_" + ["K" "P" "I" "D" "FF"], "MC_RR_INT_LIM", "MC_PR_INT_LIM", "MC_YR_INT_LIM", "MC_YAW_TQ_CUTOFF"])
%[text] ### Run it: what the integrator does under saturation
%[text] All three axes see the same constant rate error and no acceleration. In the shaded time the allocator reports saturation upwards.
rateError = frames.degToRad(20);
t = 0:p.dt1:3;
saturated = t >= 1 & t < 2;
s = ctrl.rateControlInit(k.gains);
[torque, integral] = deal(zeros(3, numel(t)));
for n = 1:numel(t)
    flag = repmat(saturated(n), 3, 1);
    [torque(:, n), s] = ctrl.rateControl(rateError * ones(3, 1), zeros(3, 1), zeros(3, 1), false, flag, false(3, 1), s, k.gains, p.dt1);
    integral(:, n) = s.rate_int;
end
tiledlayout(2, 1, TileSpacing="compact")
nexttile
plot(t, torque, LineWidth=1.5)
xregion(1, 2)
ylabel("Torque setpoint (1)")
legend("Roll", "Pitch", "Yaw", Location="southeast")
grid on
nexttile
plot(t, integral, LineWidth=1.5)
xregion(1, 2)
xlabel("Time (s)")
ylabel("Integrator (1)")
grid on
%[text] **What the plot shows.** The integrator climbs in a straight line, stops while the axis is saturated and goes on after it. The yaw torque starts at zero and rises with the time constant of its filter; roll and pitch jump at once. Roll and pitch lie on each other where their gains are equal.

%[appendix]{"version":"1.0"}
%---
%[metadata:view]
%   data: {"layout":"inline"}
%---
