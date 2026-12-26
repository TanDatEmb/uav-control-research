%[text] # Control allocation: from torque and thrust to four motor commands
%[text] The rate controller asks for a torque, the position controller for a thrust. This part shares them among the four motors and gives way in a fixed order when a motor reaches its limit, after PX4 v1.18.0.
%[text] Every section has the same four parts: the equations, the lines of `src/` that compute them, the parameters, and a run of the same functions with a plot. The values come from `config/` when you run the page.
[p, k] = home_setup();
%%
%[text] %[text:anchor:effectiveness] ## Effectiveness: what each motor does to the body
%[text] The matrix $ B $ has one column per rotor: the torque and the force that the rotor gives for a full command. It is computed once, before the run. Function: [effectivenessMatrix.m](../../src/+alloc/effectivenessMatrix.m).
%[text] ### Equations
%[text] A rotor at the position $ \\vec{r}\_i $ pushes along $ \\vec{a} = (0,\\; 0,\\; -1) $, up in the FRD frame. Its torque has two parts, the lever arm and the reaction of the propeller:
%[text]{"align":"center"} $ B\_{1:3,i} = C\_T\\,(\\vec{r}\_i \\times \\vec{a}) - C\_T K\_M\\,\\vec{a}, \\qquad B\_{4:6,i} = C\_T\\,\\vec{a} $
%[text] The rows are the torques about x, y, z and the forces along x, y, z. The sign of $ K\_M $ is the direction of rotation.
%[text] ```matlabCodeExample
%[text] % src/+alloc/effectivenessMatrix.m
%[text] B(1:3, i) = ct(i) * cross(pos(:, i), axisA) - ct(i) * km(i) * axisA;
%[text] B(4:6, i) = ct(i) * axisA;
%[text] ```
%[text] ### Symbols
%[text] The table names rotor 0; the other rotors have the same names with their own number.
%[text:table]
%[text] | Symbol | Meaning | Unit | Parameter |
%[text] | --- | --- | --- | --- |
%[text] | $ \\vec{r}\_i $ | rotor position in FRD | m | `CA_ROTOR0_PX`, `CA_ROTOR0_PY`, `CA_ROTOR0_PZ` |
%[text] | $ K\_M $ | torque per thrust, with the spin sign | m | `CA_ROTOR0_KM` |
%[text] | $ C\_T $ | thrust coefficient of PX4; it cancels in the next section | 1 | `CA_ROTOR0_CT` |
%[text:table]
home_values(p, k, "p.alloc.CA_ROTOR" + [0 1 2 3]' + "_" + ["PX" "PY" "KM"])
%[text] ### Run it: the part of each rotor
%[text] Each group of bars is one row of $ B $, divided by its largest entry so that the rows can be compared.
B = alloc.effectivenessMatrix(p.alloc);
rows = [1 2 3 6];
bar(["Roll" "Pitch" "Yaw" "Force z"], B(rows, :) ./ max(abs(B(rows, :)), [], 2))
ylabel("Share of the largest entry (1)")
legend("Rotor " + (0:3), Location="southoutside", Orientation="horizontal")
grid on
%[text] **What the plot shows.** Rotors on the left side roll the vehicle to the right, rotors in front pitch the nose up, and the two directions of rotation turn it to opposite sides. The force is negative for all four: z points down.
%%
%[text] %[text:anchor:mixer] ## Mixer: the normalised inverse
%[text] The mixer $ M $ is the pseudo-inverse of $ B $, scaled so that a command of one means the same for every vehicle. It is computed once, before the run. Function: [mixMatrix.m](../../src/+alloc/mixMatrix.m).
%[text] ### Equations
%[text]{"align":"center"} $ M = (B^T B)^{-1} B^T $
%[text] Each column is divided by its scale $ s $. Roll and pitch share the larger of their two values, $ n $ counts the entries that are not zero:
%[text]{"align":"center"} $ s\_{roll} = s\_{pitch} = \\max\_{j = 1, 2}\\sqrt{\\frac{\\sum\_i M\_{ij}^2}{n\_j/2}}, \\qquad s\_{yaw} = \\max\_i M\_{i3}, \\qquad s\_{thrust} = \\frac{1}{n}\\sum\_i \\left\\|M\_{i6}\\right\\| $
%[text] The columns of the forces x and y are zero for this vehicle and take the scale of z. After the division, very small entries are set to zero.
%[text] ```matlabCodeExample
%[text] % src/+alloc/mixMatrix.m
%[text] G = B' * B;
%[text] % ...
%[text] M = G \\ B';
%[text] % ...
%[text] rollScale = sqrt(sum(M(:, 1) .^ 2) / (nRoll / 2));
%[text] % ...
%[text] scale(1) = max(rollScale, pitchScale);
%[text] scale(2) = scale(1);
%[text] scale(3) = max(M(:, 3));
%[text] ```
%[text] ### Run it: the mixer of this vehicle
[M, scale] = alloc.mixMatrix(B);
array2table(M, VariableNames=["Roll" "Pitch" "Yaw" "Fx" "Fy" "Fz"], RowNames="Rotor " + (0:3))
bar("Rotor " + (0:3), M(:, [1 2 3 6]))
ylabel("Mixer entry (1)")
legend("Roll", "Pitch", "Yaw", "Force z", Location="southoutside", Orientation="horizontal")
grid on
%[text] **What the plot shows.** A yaw command moves every motor by the full amount, a roll or pitch command by less. A negative force z (up) raises all four motors by the same amount.
%%
%[text] %[text:anchor:allocate] ## Allocation with desaturation
%[text] When the sum of all commands asks a motor for more than it can give, something has to give way. PX4 decides the order: thrust first, yaw last in line for what is left. Block: `flight_stack/allocation_and_output/control_allocator`, function: [allocate.m](../../src/+alloc/allocate.m).
%[text] ### Step 1: mix without yaw
%[text] $ \\vec{c} $ holds the setpoints of torque and thrust, $ \\vec{m}\_j $ is column $ j $ of the mixer:
%[text]{"align":"center"} $ \\vec{u} = \\sum\_{j \\ne yaw} \\vec{m}\_j\\,c\_j $
%[text] ```matlabCodeExample
%[text] % src/+alloc/allocate.m
%[text] u = M(:, 1) * cs(1) + M(:, 2) * cs(2) + M(:, 4) * cs(4) + M(:, 5) * cs(5) + M(:, 6) * cs(6);
%[text] ```
%[text] ### Step 2: the desaturation step
%[text] To bring the motors back into their range, the commands move along one column $ \\vec{m} $. For each motor outside the range, $ k\_i $ is the move that puts it exactly on its limit:
%[text]{"align":"center"} $ k\_i = \\frac{u\_{lim,i} - u\_i}{m\_i}, \\qquad K(\\vec{u}) = \\min(0,\\; \\min\_i k\_i) + \\max(0,\\; \\max\_i k\_i) $
%[text] The move is made once in full, then once more by half of what is still needed. This leaves the error in the middle when one motor is too high and another too low:
%[text]{"align":"center"} $ \\vec{u} \\leftarrow \\vec{u} + K(\\vec{u})\\,\\vec{m}, \\qquad \\vec{u} \\leftarrow \\vec{u} + \\frac{1}{2}K(\\vec{u})\\,\\vec{m} $
%[text] Motors with a very small entry $ m\_i $ are skipped.
%[text] ```matlabCodeExample
%[text] % src/+alloc/allocate.m
%[text] u = u + gain * vec;
%[text] gain = 0.5 * desaturationGain(vec, u, lo, hi);
%[text] u = u + gain * vec;
%[text] % ...
%[text] if u(i) < lo(i)
%[text]     k = (lo(i) - u(i)) / vec(i);
%[text]     kMin = min(kMin, k);
%[text]     kMax = max(kMax, k);
%[text] end
%[text] if u(i) > hi(i)
%[text]     k = (hi(i) - u(i)) / vec(i);
%[text]     kMin = min(kMin, k);
%[text]     kMax = max(kMax, k);
%[text] end
%[text] % ...
%[text] gain = kMin + kMax;
%[text] ```
%[text] ### Step 3: the order
%[text] The thrust may only be reduced, never raised, to save roll and pitch. Then roll and pitch give way, then yaw is added and gives way. For yaw the upper limit is a little higher, and the thrust is reduced once more to make room for it. At the end every command is cut to its range.
%[text] ```matlabCodeExample
%[text] % src/+alloc/allocate.m
%[text] u = desaturate(u, M(:, 6), lo, hi, true);
%[text] u = desaturate(u, M(:, 1), lo, hi, false);
%[text] u = desaturate(u, M(:, 2), lo, hi, false);
%[text]
%[text] % mixYaw
%[text] u = u + M(:, 3) * cs(3);
%[text] u = desaturate(u, M(:, 3), lo, hi + (hi - lo) * yawMargin, false);
%[text] u = desaturate(u, M(:, 6), lo, hi, true);
%[text]
%[text] control = min(max(u, lo), hi);
%[text] ```
%[text] ### Step 4: what was not delivered
%[text] The rate controller must know which part of its torque is missing, so that its integrator does not wind up:
%[text]{"align":"center"} $ \\vec{c}\_{miss} = \\vec{c} - \\vec{s} \\circ (B\\,\\vec{u}) $
%[text] The torque counts as achieved when the squared length of its missing part is very small. Otherwise the sign of each axis tells the rate controller in which direction it is saturated.
%[text] ```matlabCodeExample
%[text] % src/+alloc/allocate.m
%[text] unallocated = cs - scale .* (B * control);
%[text] ```
%[text] ### Run it: a growing roll command at hover
%[text] The thrust setpoint stays at the hover thrust while the roll command grows from zero to one.
roll = linspace(0, 1, 101);
motors = zeros(4, numel(roll));
[rollDone, thrustDone] = deal(zeros(size(roll)));
for n = 1:numel(roll)
    [motors(:, n), status] = alloc.allocate([roll(n); 0; 0], [0; 0; -k.gains.MPC_THR_HOVER], p.M, p.alloc);
    rollDone(n) = roll(n) - status.unallocated_torque(1);
    thrustDone(n) = k.gains.MPC_THR_HOVER + status.unallocated_thrust(3);
end
tiledlayout(2, 1, TileSpacing="compact")
nexttile
plot(roll, motors([1 2], :), LineWidth=1.5)
ylabel("Motor command (1)")
legend("Right side (rotor 0)", "Left side (rotor 1)", Location="west")
grid on
nexttile
plot(roll, roll, "k--", roll, rollDone, roll, thrustDone, LineWidth=1.5)
xlabel("Roll command (1)")
ylabel("Delivered (1)")
legend("Roll command", "Roll", "Thrust", Location="northwest")
grid on
%[text] **What the plot shows.** At first the two sides move apart by the same amount. When the left motors reach their limit, the thrust goes down to keep the roll torque. When the right motors reach zero as well, no room is left and the roll torque stays below the command.
%%
%[text] %[text:anchor:motor_output] ## Motor output: from thrust to rotor speed
%[text] The allocator works with thrust, the ESC takes a speed. This step inverts the thrust curve of PX4 and scales the result to the speed range of the ESC. Block: `flight_stack/allocation_and_output/output_stage`, function: [motorOutput.m](../../src/+alloc/motorOutput.m).
%[text] ### Equations
%[text] PX4 assumes that the thrust $ u $ is a mix of a linear and a square function of the command $ x $, with the factor $ f $:
%[text]{"align":"center"} $ u = f\\,x^2 + (1 - f)\\,x $
%[text] The positive solution is, with $ b = 1 - f $:
%[text]{"align":"center"} $ x = -\\frac{b}{2f} + \\sqrt{\\frac{b^2}{4f^2} + \\frac{u}{f}}, \\qquad x = u \\;\\; (f = 0) $
%[text]{"align":"center"} $ \\omega\_{cmd} = \\omega\_{min} + x\\,(\\omega\_{max} - \\omega\_{min}) $
%[text] A motor that is disarmed or stopped gets the disarmed value.
%[text] ```matlabCodeExample
%[text] % src/+alloc/motorOutput.m
%[text] b = 1 - f;
%[text] t1 = b / (2 * f);
%[text] t2 = b * b / (4 * f * f);
%[text] % ...
%[text] x(i) = -t1 + sqrt(t2 + x(i) / f);
%[text] % ...
%[text] outputs(i) = p.SIM_GZ_EC_MIN + x(i) * (p.SIM_GZ_EC_MAX - p.SIM_GZ_EC_MIN);
%[text] ```
%[text] ### Symbols
%[text:table]
%[text] | Symbol | Meaning | Unit | Parameter |
%[text] | --- | --- | --- | --- |
%[text] | $ f $ | thrust model factor | 1 | `THR_MDL_FAC` |
%[text] | $ \\omega\_{min} $, $ \\omega\_{max} $ | speed range of the ESC | rad/s | `SIM_GZ_EC_MIN`, `SIM_GZ_EC_MAX` |
%[text] | $ \\omega\_{cmd} $ when disarmed | disarmed value | rad/s | `SIM_GZ_EC_DIS` |
%[text:table]
home_values(p, k, "p.alloc." + ["THR_MDL_FAC" "SIM_GZ_EC_MIN" "SIM_GZ_EC_MAX" "SIM_GZ_EC_DIS"])
%[text] ### Run it: is the real thrust linear in the command?
%[text] The second plot puts the speed into the thrust law of the propeller, $ T = k\_F\\,\\omega^2 $. A straight line means that the controller sees the same gain at every thrust.
control = linspace(0, 1, 101);
linearModel = p.alloc;
linearModel.THR_MDL_FAC = 0;
speed = zeros(2, numel(control));
for n = 1:numel(control)
    [~, out] = alloc.motorOutput(control(n) * ones(4, 1), true, p.alloc);
    [~, outLinear] = alloc.motorOutput(control(n) * ones(4, 1), true, linearModel);
    speed(:, n) = [out.output(1); outLinear.output(1)];
end
thrust = p.propulsion.motor_thrust_coeff_n_s2 * speed .^ 2;
tiledlayout(1, 2, TileSpacing="compact")
nexttile
plot(control, speed, LineWidth=1.5)
xlabel("Motor command u (1)")
ylabel("Rotor speed command (rad/s)")
legend("With the factor f", "Without (f = 0)", Location="southeast")
grid on
nexttile
plot(control, thrust, LineWidth=1.5)
xlabel("Motor command u (1)")
ylabel("Thrust of one rotor (N)")
grid on
%[text] **What the plot shows.** With the factor $ f $ the thrust is much closer to a straight line than without it. It is not exact, because the ESC does not start at zero speed and the thrust curve is an approximation.

%[appendix]{"version":"1.0"}
%---
%[metadata:view]
%   data: {"layout":"inline"}
%---
