%[text] # Body: from the forces to the motion
%[text] All forces on the vehicle are added, the rigid body moves under them, and the ground pushes back when the feet touch it.
%[text] Every section has the same four parts: the equations, the lines of `src/` that compute them, the parameters, and a run of the same functions with a plot. The values come from `config/` when you run the page.
[p, k] = home_setup();
%%
%[text] %[text:anchor:wrench_sum] ## Sum of forces and moments
%[text] Block: `vehicle/physics/wrench_sum`, function: [wrenchSum.m](../../src/+plant/wrenchSum.m). $ \\vec{F}\_i $ and $ \\vec{M}\_i $ come from the hub of rotor $ i $ at the position $ \\vec{r}\_i $, the index $ a $ is the drag of the airframe and $ e $ an external push:
%[text]{"align":"center"} $ \\vec{F} = \\vec{F}\_a + \\vec{F}\_e + \\sum\_i \\vec{F}\_i, \\qquad \\vec{\\tau} = \\vec{\\tau}\_a + \\vec{\\tau}\_e + \\sum\_i \\left(\\vec{r}\_i \\times \\vec{F}\_i + \\vec{M}\_i\\right) $
%[text] ```matlabCodeExample
%[text] % src/+plant/wrenchSum.m
%[text] force_frd_n = force_frd_n + f;
%[text] torque_frd_nm = torque_frd_nm + cross(p_rotor(i).position_frd_m, f) + rotor_wrench.moment_frd_nm(:, i);
%[text] ```
%[text] The external push is the sum of all events that are active at the plant step $ n $. An event is active from its start step up to, but not including, its end step. Block: `scenario/push_events/external_wrench_events`, function: [externalWrench.m](../../src/+plant/externalWrench.m).
%[text] ```matlabCodeExample
%[text] % src/+plant/externalWrench.m
%[text] if k >= events.start_step(e) && k < events.end_step(e)
%[text]     wrench.force_frd_n = wrench.force_frd_n + events.force_frd_n(:, e);
%[text]     wrench.torque_frd_nm = wrench.torque_frd_nm + events.torque_frd_nm(:, e);
%[text] end
%[text] ```
%%
%[text] %[text:anchor:rigid_body] ## Rigid body
%[text] Block: `vehicle/physics/rigid_body`, functions: [rigidBodyStep.m](../../src/+plant/rigidBodyStep.m), [rk4Step.m](../../src/+plant/rk4Step.m) and [rigidBodyDerivativeCore.m](../../src/+plant/private/rigidBodyDerivativeCore.m).
%[text] ### Equations of motion
%[text] The state holds the position and velocity in NED, the attitude quaternion $ q $ (body to world) and the body rates $ \\vec{\\omega} $ in FRD:
%[text]{"align":"center"} $ \\dot{\\vec{p}} = \\vec{v}, \\qquad \\dot{\\vec{v}} = g\\,\\hat{e}\_3 + \\frac{1}{m}R(q)\\,\\vec{F} $
%[text]{"align":"center"} $ \\dot{q} = \\frac{1}{2}\\,q \\otimes (0,\\; \\vec{\\omega}), \\qquad \\dot{\\vec{\\omega}} = I^{-1}\\left(\\vec{\\tau} - \\vec{\\omega} \\times I\\vec{\\omega}\\right) $
%[text] ```matlabCodeExample
%[text] % src/+plant/private/rigidBodyDerivativeCore.m
%[text] dpos = vel;
%[text] dvel = [0; 0; g] + frames.rotateBodyToWorld(q, forceBody) / m;
%[text] dq = frames.quatDerivative(q, w);
%[text] dw = I \\ (torqueBody - cross(w, I * w));
%[text] ```
%[text] ### One step: Runge-Kutta of fourth order
%[text] The forces of the rotors stay constant during the step $ \\Delta t $. The force of the ground is computed anew at each of the four stages, because the feet are stiff springs. At the end the quaternion gets its unit length back:
%[text]{"align":"center"} $ k\_1 = f(x), \\quad k\_2 = f\\left(x + \\frac{\\Delta t}{2}k\_1\\right), \\quad k\_3 = f\\left(x + \\frac{\\Delta t}{2}k\_2\\right), \\quad k\_4 = f(x + \\Delta t\\,k\_3) $
%[text]{"align":"center"} $ x^{+} = x + \\frac{\\Delta t}{6}(k\_1 + 2k\_2 + 2k\_3 + k\_4), \\qquad q^{+} \\leftarrow \\frac{q^{+}}{\\left\\|q^{+}\\right\\|} $
%[text] ```matlabCodeExample
%[text] % src/+plant/rk4Step.m
%[text] k1 = stage(x);
%[text] k2 = stage(x + 0.5 * dt * k1);
%[text] k3 = stage(x + 0.5 * dt * k2);
%[text] k4 = stage(x + dt * k3);
%[text] xNext = x + (dt / 6) * (k1 + 2 * k2 + 2 * k3 + k4);
%[text] % ...
%[text] xNext(7:10) = frames.quatNormalize(xNext(7:10));
%[text] ```
%[text] ### Symbols
%[text:table]
%[text] | Symbol | Meaning | Unit | Parameter |
%[text] | --- | --- | --- | --- |
%[text] | $ m $ | mass of the whole vehicle | kg | `mass_properties.mass_kg` |
%[text] | $ I $ | inertia about the body axes | kg m² | `mass_properties.inertia_kg_m2` |
%[text] | $ g $ | gravity | m/s² | `vehicle.gravity_m_s2` |
%[text] | $ \\Delta t $ | plant step | s | `dt0` |
%[text:table]
home_values(p, k, ["p.mass_properties.mass_kg" "p.mass_properties.inertia_kg_m2" "p.vehicle.gravity_m_s2" "p.dt0"])
%[text] ### Run it: a short roll torque in hover
%[text] The thrust carries the weight all the time. A torque acts to the right for a moment and then to the left for the same time.
torque = 0.05;
pulse = 0.2;
t = 0:p.dt0:1;
x = [zeros(6, 1); 1; zeros(6, 1)];
weight = p.mass_properties.mass_kg * p.vehicle.gravity_m_s2;
states = zeros(13, numel(t));
for n = 1:numel(t)
    states(:, n) = x;
    tau = torque * ((t(n) < pulse) - (t(n) >= pulse && t(n) < 2 * pulse));
    x = plant.rk4Step(x, [0; 0; -weight], [tau; 0; 0], p.dt0, plant.withMassProperties(p.vehicle, p.mass_properties));
end
angles = frames.radToDeg(frames.quatToEuler(states(7:10, :)));
tiledlayout(2, 1, TileSpacing="compact")
nexttile
yyaxis left
plot(t, frames.radToDeg(states(11, :)), LineWidth=1.5)
ylabel("Roll rate (deg/s)")
yyaxis right
plot(t, angles(1, :), LineWidth=1.5)
ylabel("Roll angle (deg)")
grid on
nexttile
plot(t, states(5, :), t, states(6, :), LineWidth=1.5)
xlabel("Time (s)")
ylabel("Velocity (m/s)")
legend("East", "Down", Location="northwest")
grid on
%[text] **What the plot shows.** The rate is the integral of the torque, the angle the integral of the rate. With the roll angle the thrust pulls the vehicle to the east, and because it is no longer straight up the vehicle also begins to sink.
%%
%[text] %[text:anchor:contact] ## Ground contact
%[text] Four feet stand on flat ground, each one a spring with a damper and friction. The force is part of the rigid body block. Functions: [contactWrench.m](../../src/+plant/contactWrench.m) and [contactWrenchCore.m](../../src/+plant/private/contactWrenchCore.m).
%[text] ### Equations
%[text] For the foot $ j $ at $ \\vec{r}\_j $ in the body frame, the depth $ d\_j $ below the ground and the speed in the world frame are:
%[text]{"align":"center"} $ d\_j = z + \\left(R\\,\\vec{r}\_j\\right)\_z - z\_{ground}, \\qquad \\vec{v}\_j = \\vec{v} + R\\,(\\vec{\\omega} \\times \\vec{r}\_j) $
%[text] The ground pushes up with $ N\_j $ and never pulls. The damping fades in over the first small depth $ d\_0 $, so the force has no jump at touchdown:
%[text]{"align":"center"} $ N\_j = \\max\\left(0,\\; k\\,d\_j + c\\,S(d\_j)\\,v\_{j,z}\\right), \\qquad S = u^2(3 - 2u), \\quad u = \\mathrm{clamp}\\left(\\frac{d\_j}{d\_0},\\; 0,\\; 1\\right) $
%[text] Friction acts against the sliding speed $ \\vec{v}\_{t,j} $ along the ground. The small speed $ v\_s $ makes it smooth around zero:
%[text]{"align":"center"} $ \\vec{f}\_j = \\left(-\\mu N\_j\\frac{\\vec{v}\_{t,j}}{\\sqrt{\\left\\|\\vec{v}\_{t,j}\\right\\|^2 + v\_s^2}},\\; -N\_j\\right) $
%[text]{"align":"center"} $ \\vec{F}\_c = \\sum\_j R^T\\vec{f}\_j, \\qquad \\vec{\\tau}\_c = \\sum\_j \\vec{r}\_j \\times R^T\\vec{f}\_j $
%[text] ```matlabCodeExample
%[text] % src/+plant/private/contactWrenchCore.m
%[text] u = min(max(depth / cp.ramp, 0, "includenan"), 1, "includenan");
%[text] % ...
%[text] s = vt / sqrt(vt.' * vt + cp.vs^2);   % |s| < 1: smooth regularised direction
%[text] fWorld = [-cp.mu * normal(i) * s; -normal(i)];            % friction opposes sliding, normal pushes up (-z)
%[text] fBody = frames.rotateWorldToBody(q, fWorld);
%[text] force = force + fBody;
%[text] torque = torque + cross(cp.feet(:, i), fBody);
%[text] ```
%[text] ### At rest on the ground
%[text] A run that starts on the ground begins at the depth where the $ N $ springs carry the weight, so nothing moves at the start ([groundRestState.m](../../src/+plant/groundRestState.m)):
%[text]{"align":"center"} $ d\_{rest} = \\frac{m\\,g}{N\\,k} $
%[text] ```matlabCodeExample
%[text] % src/+plant/groundRestState.m
%[text] depth = m * g / (n * k);
%[text] ```
%[text] ### Symbols
%[text:table]
%[text] | Symbol | Meaning | Unit | Parameter |
%[text] | --- | --- | --- | --- |
%[text] | $ \\vec{r}\_j $ | position of the feet, one column per foot | m | `contact_pos_frd_m` |
%[text] | $ k $, $ c $ | stiffness and damping of a foot | N/m, N s/m | `stiffness_n_m`, `damping_n_s_m` |
%[text] | $ d\_0 $ | depth over which the damping fades in | m | `damping_ramp_depth_m` |
%[text] | $ \\mu $, $ v\_s $ | friction coefficient, smoothing speed | 1, m/s | `friction_coefficient`, `friction_regularization_speed_m_s` |
%[text] | $ z\_{ground} $ | height of the ground, down positive | m | `ground_z_ned_m` |
%[text:table]
home_values(p, k, "p.contact." + ["contact_pos_frd_m" "stiffness_n_m" "damping_n_s_m" "damping_ramp_depth_m" "friction_coefficient" "friction_regularization_speed_m_s" "ground_z_ned_m"])
%[text] ### Run it: a fall from a small height
%[text] The motors are off and the vehicle falls while it moves to the north.
dropHeight = 0.05;
t = 0:p.dt0:0.6;
vehicle = plant.withMassProperties(p.vehicle, p.mass_properties);
x = plant.groundRestState(vehicle, p.contact);
restZ = x(3);
x(3) = x(3) - dropHeight;
x(4) = 0.3;
[height, north, push] = deal(zeros(size(t)));
for n = 1:numel(t)
    force = plant.contactWrench(x, p.contact);
    [height(n), north(n), push(n)] = deal(restZ - x(3), x(4), -force(3));
    x = plant.rk4Step(x, zeros(3, 1), zeros(3, 1), p.dt0, vehicle, p.contact);
end
tiledlayout(3, 1, TileSpacing="compact")
nexttile
plot(t, 1000 * height, LineWidth=1.5)
ylabel("Height (mm)")
grid on
nexttile
plot(t, push / (p.mass_properties.mass_kg * p.vehicle.gravity_m_s2), LineWidth=1.5)
ylabel("Ground force / weight (1)")
grid on
nexttile
plot(t, north, LineWidth=1.5)
xlabel("Time (s)")
ylabel("Speed north (m/s)")
grid on
%[text] **What the plot shows.** At touchdown the force is many times the weight for a very short time, then it settles at the weight. The friction stops the motion to the north only while the feet press on the ground.
%%
%[text] %[text:anchor:truth] ## Truth: what the vehicle really does
%[text] The truth topics hold the state and its derivative at the start of a step. They go to the log and to the estimator of the next page, never directly to a controller. Block: `vehicle/wind_and_truth/truth_publisher`, functions: [truthPublisher.m](../../src/+plant/truthPublisher.m) and [truthTopics.m](../../src/+plant/truthTopics.m).
%[text] The acceleration uses the sum of forces of the step before, plus the ground force at the state of now:
%[text]{"align":"center"} $ \\dot{x} = f\\left(x\_n,\\; \\vec{F}\_{n-1} + \\vec{F}\_c(x\_n),\\; \\vec{\\tau}\_{n-1} + \\vec{\\tau}\_c(x\_n)\\right) $
%[text] ```matlabCodeExample
%[text] % src/+plant/truthPublisher.m
%[text] dx = plant.rigidBodyDerivative(x, force_frd_n + contactForce, torque_frd_nm + contactTorque, ...
%[text]     plant.withMassProperties(vehicle, mass_properties));
%[text] ```

%[appendix]{"version":"1.0"}
%---
%[metadata:view]
%   data: {"layout":"inline"}
%---
