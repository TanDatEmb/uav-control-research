%[text] # Control: from the wanted position to the motor request
%[text] A multicopter cannot move sideways directly. It has to tilt, to tilt it has to turn, and to turn it needs a moment. The control follows this chain with four loops, each around a faster one. This chapter derives the loops, shows by one number whether two neighbours fit together, and says where the limits lie. Section 3 is a form: put in the numbers of a vehicle and its gains, run the page, and every result and plot below is computed for them.
%[text:tableOfContents]{"heading":"Contents"}
%%
%[text] ## 1. Conventions
%[text] The world frame points north, east and down, the body frame forward, right and down. The attitude $ q $ turns body vectors into the world. The index $ sp $ marks a wanted value (setpoint). Thrust and moment requests have no unit and carry a bar. For the thrust, one stands for the full range of the motors. For a moment it is only a scale: the largest moment that the motors can deliver belongs to a request that depends on the geometry and is given in the chapter on allocation. In hover, $ \\bar{T}\_h $ is the thrust request.
%[text:table]
%[text] | Symbol | Meaning | Unit |
%[text] | --- | --- | --- |
%[text] | $ \\vec{p} $, $ \\vec{v} $, $ \\vec{a} $ | position, velocity, acceleration, world frame | m, m/s, m/s² |
%[text] | $ \\vec{\\omega}\_b $ | angular velocity, body frame | rad/s |
%[text] | $ \\bar{\\tau}\_x $ | moment request about one axis, here roll; $ \\omega\_{b,x} $ is the rate about it | 1 |
%[text] | $ b $ | angular acceleration for the request one | rad/s² |
%[text] | $ \\tau\_m $ | time constant of the motors | s |
%[text] | $ P $, $ I $, $ D $ | gains, with the index of their loop: $ \\omega $ rate, $ q $ attitude, $ v $ velocity, $ p $ position | |
%[text] | $ \\Omega\_\\omega $, $ \\Omega\_q $, $ \\Omega\_v $, $ \\Omega\_p $ | bandwidth of the four loops | rad/s |
%[text:table]
%%
%[text] ## 2. Assumptions
%[text] 1. The controllers know position, velocity and attitude exactly.
%[text] 2. For the design, the axes are independent and all angles are small. The program itself has no such limit.
%[text] 3. The thrust is proportional to the request, which needs a thrust at idle speed that is small compared with the weight, and the motors follow a request like a first-order lag.
%[text] 4. The controllers run so often that they act like continuous ones. \
%%
%[text] ## 3. Parameters: the form
%[text] Replace `[]` by a number. An empty field keeps the value of this project; an empty $ b $ is computed from geometry, motors and inertia. The gains hold for roll and for the horizontal position.
[project, gains] = home_setup();
c = control_data(project, gains, ...
    b = [], ...       % rad/s^2, angular acceleration for the request one
    taum = [], ...    % s, time constant of the motors
    Prate = [], ...   % s/rad
    Irate = [], ...   % 1/rad
    Drate = [], ...   % s^2/rad
    Patt = [], ...    % 1/s
    wref = [], ...    % rad/s, frequency of the reference model
    Pvel = [], ...    % 1/s
    Ivel = [], ...    % 1/s^2
    Dvel = [], ...    % 1
    Ppos = [], ...    % 1/s
    vmax = [], ...    % m/s, largest horizontal speed
    tilt = []);       % deg, largest tilt
control_parameters(c, "inner")
control_parameters(c, "outer")
%%
%[text] ## 4. Theory
%[text] ### 4.1 One loop around another
%[text] Take a loop that follows its setpoint with the bandwidth $ \\Omega\_i $, like a first-order lag, and close a proportional loop with the gain $ \\Omega\_o $ around the integral of its output. This is the case for an attitude around a rate, or a position around a velocity. Together they form a system of second order:
%[text]{"align":"center"} $ \\ddot{x} + \\Omega\_i\\,\\dot{x} + \\Omega\_i\\,\\Omega\_o\\,x = \\Omega\_i\\,\\Omega\_o\\,x\_{sp} \\qquad (1) $
%[text] Its natural frequency is $ \\sqrt{\\Omega\_i \\Omega\_o} $, and its damping depends only on the ratio of the two bandwidths:
%[text]{"align":"center"} $ \\zeta = \\frac{1}{2}\\,\\sqrt{\\frac{\\Omega\_i}{\\Omega\_o}}, \\qquad \\mathrm{overshoot} = \\exp\\left( -\\frac{\\pi\\,\\zeta}{\\sqrt{1 - \\zeta^2}} \\right) \\quad (\\zeta \< 1) \\qquad (2) $
%[text] So the inner loop has to be faster than the outer one. With a ratio of four there is no overshoot at all; with a ratio of two it is about four percent. This rule holds for every vehicle and is the reason for the order of the loops: rate, attitude, velocity, position.
control_universal(c)
%[text] **Figure 1.** Left: step responses of (1) for three ratios of the bandwidths. Right: overshoot (2) over the ratio; the marks are the loops of the form.
%%
%[text] %[text:anchor:rate_control] ### 4.2 Rate loop
%[text] The moment request $ \\bar{\\tau}\_x $ turns the body with the angular acceleration $ b\\,\\bar{\\tau}\_x $. For the largest moment $ \\tau\_{x,max} $ of the motors and the moment of inertia $ I\_{xx} $, $ b $ is proportional to $ \\tau\_{x,max}/I\_{xx} $. The controller is
%[text]{"align":"center"} $ \\bar{\\tau}\_x = P\_\\omega\\,e + x\_I - D\_\\omega\\,\\dot{\\omega}\_{b,x}, \\qquad \\dot{x}\_I = I\_\\omega\\,e, \\qquad e = \\omega\_{b,x,sp} - \\omega\_{b,x} \\qquad (3) $
%[text] The derivative acts on the measured acceleration and not on the error, so a jump of the setpoint gives no kick. Without the integral part and with ideal motors, the loop is a first-order lag with the bandwidth
%[text]{"align":"center"} $ \\Omega\_\\omega = \\frac{b\\,P\_\\omega}{1 + b\\,D\_\\omega} \\qquad (4) $
%[text] The motors delay the moment by $ \\tau\_m $. This makes the loop second order with the damping
%[text]{"align":"center"} $ \\zeta\_\\omega = \\frac{1 + b\\,D\_\\omega}{2\\,\\sqrt{b\\,P\_\\omega\\,\\tau\_m}} \\qquad (5) $
%[text] The motors are thus the innermost loop, and they set the speed of everything else: a large $ P\_\\omega $ needs fast motors, and $ D\_\\omega $ buys some damping. The integral part removes a lasting error, for example from a centre of mass that is off the middle. When the motors cannot deliver the wanted moment, the integral stops growing in the direction of what is missing.
%[text] %[text:anchor:attitude_control] ### 4.3 Attitude loop
%[text] The turn that is missing between the attitude $ q $ and the wanted one is $ q^{-1} \\otimes q\_{ref} $. Twice its vector part is an error vector in the body frame, equal to the angle for small errors; of the two signs of the quaternion, the one with a scalar part that is not negative is used. The loop is proportional:
%[text]{"align":"center"} $ \\vec{\\omega}\_{b,sp} = P\_q\\,2\\,\\mathrm{Im}\\left( q^{-1} \\otimes q\_{ref} \\right), \\qquad \\Omega\_q = P\_q \\qquad (6) $
%[text] A jump of the setpoint would ask for a jump of the rate. A reference model therefore smooths it first. It is critically damped with the frequency $ \\omega\_n $; for one axis
%[text]{"align":"center"} $ \\ddot{\\varphi}\_{ref} = \\omega\_n^2\\,(\\varphi\_{sp} - \\varphi\_{ref}) - 2\\,\\omega\_n\\,\\dot{\\varphi}\_{ref} \\qquad (7) $
%[text] Tilt and heading are not equally important. The tilt decides where the thrust points and thus whether the vehicle stays in the air, and yaw is the weakest axis. The error is therefore split. The shortest rotation $ q\_t $ that brings the thrust axis into place is asked for in full; of the remaining rotation about the thrust axis, with the angle $ \\alpha $, only a share $ w \\le 1 $:
%[text]{"align":"center"} $ q\_{ref} \\rightarrow (q\_t \\otimes q) \\otimes \\left( \\cos\\frac{w \\alpha}{2},\\,0,\\,0,\\,\\sin\\frac{w \\alpha}{2} \\right) \\qquad (8) $
%[text] With a small $ w $, even a large error of the heading hardly changes the axis about which the tilt is corrected. The yaw gain is divided by $ w $, so that small errors of the heading are still corrected with the full gain.
%[text] ### 4.4 Velocity and position loop
%[text] The position error gives a wanted velocity, and the velocity error a wanted acceleration:
%[text]{"align":"center"} $ \\vec{v}\_{sp} = P\_p\\,(\\vec{p}\_{sp} - \\vec{p}), \\qquad \\Omega\_p = P\_p \\qquad (9) $
%[text]{"align":"center"} $ \\vec{a}\_{sp} = P\_v\\,(\\vec{v}\_{sp} - \\vec{v}) + \\vec{x}\_{I,v} - D\_v\\,\\vec{a}\_f, \\qquad \\dot{\\vec{x}}\_{I,v} = I\_v\\,(\\vec{v}\_{sp} - \\vec{v}), \\qquad \\Omega\_v = \\frac{P\_v}{1 + D\_v} \\qquad (10) $
%[text] Here $ \\vec{a}\_f $ is the derivative of the measured velocity after a low-pass filter. If a steady wind pushes with the acceleration $ a\_w $, the loops without an integral part come to rest beside the target, at the distance
%[text]{"align":"center"} $ \\Delta p = \\frac{a\_w}{P\_v\\,P\_p} \\qquad (11) $
%[text] The integral part $ \\vec{x}\_{I,v} $ removes this error. It learns the tilt that holds the vehicle against the wind.
%[text] %[text:anchor:thrust_to_attitude] ### 4.5 From the acceleration to thrust and attitude
%[text] The thrust has to deliver the wanted acceleration and carry the weight. Since it acts along the negative body axis $ \\hat{z}\_b $, its direction fixes the tilt:
%[text]{"align":"center"} $ \\hat{z}\_b = \\frac{(-a\_x,\\,-a\_y,\\,g)}{\|(-a\_x,\\,-a\_y,\\,g)\|}, \\qquad \\bar{T}\_z = \\bar{T}\_h \\left( \\frac{a\_z}{g} - 1 \\right), \\qquad \\vec{\\bar{T}} = \\frac{\\bar{T}\_z}{\\hat{z}\_b \\cdot \\hat{e}\_z}\\,\\hat{z}\_b \\qquad (12) $
%[text] The division keeps the vertical part at its wanted value while the vehicle tilts. The direction uses $ g $ and not $ g - a\_z $, so the wanted tilt does not depend on the vertical request. The price is a horizontal acceleration that is the wanted one times $ 1 - a\_z/g $; it is exact only for $ a\_z = 0 $, and $ a\_z $ has to stay below $ g $. The heading $ \\psi\_{sp} $ is still free and gives the other two axes, with $ \\hat{y}\_c = (-\\sin\\psi\_{sp},\\,\\cos\\psi\_{sp},\\,0) $:
%[text]{"align":"center"} $ \\hat{x}\_b = \\frac{\\hat{y}\_c \\times \\hat{z}\_b}{\|\\hat{y}\_c \\times \\hat{z}\_b\|}, \\qquad \\hat{y}\_b = \\hat{z}\_b \\times \\hat{x}\_b \\qquad (13) $
%[text] The three axes are the columns of the rotation matrix of the attitude setpoint.
%[text] ### 4.6 Limits
%[text] Speed, tilt, turn rate and thrust are limited. With the largest tilt $ \\theta\_{max} $ and the largest thrust request $ \\bar{T}\_{max} $, the vehicle can keep its height only while its horizontal acceleration is at most
%[text]{"align":"center"} $ a\_{max} = g\\,\\min\\left( \\tan\\theta\_{max},\\; \\sqrt{\\frac{\\bar{T}\_{max}^2}{\\bar{T}\_h^2} - 1} \\right) \\qquad (14) $
%[text] When a request exceeds the limits, a set share of the thrust is kept for the horizontal direction; beyond it the height comes first, and the horizontal thrust gets what is left. The integral part must not collect an error that cannot be corrected. In the horizontal plane, the error that enters $ \\vec{x}\_{I,v} $ is reduced by the missing acceleration whenever the possible acceleration is smaller than the wanted one, also when only the vertical request makes it smaller:
%[text]{"align":"center"} $ \\vec{e}\_v \\leftarrow \\vec{e}\_v - \\frac{2}{P\_v}\\,(\\vec{a}\_{sp} - \\vec{a}\_{possible}) \\qquad (15) $
%[text] In the vertical direction the integral simply stops when the thrust is at a limit and the error points further into it.
%%
%[text] ## 5. Results for the values of the form
control_character(c)
%[text] The bandwidths should fall from line to line. A factor of four between two neighbours avoids overshoot, and below two it becomes clearly visible. A damping below about one half means that two neighbours are too close: the vehicle then swings after each step.
%%
%[text] ## 6. Experiments
%[text] The controllers of the program fly a simple vehicle that consists only of the parts named in the text, so that each loop can be compared with its theory. The theory curves are the solutions of the linear equations. An agreement shows that the program contains these controllers; the behaviour of the complete vehicle is shown by the simulation model.
%[text] ### 6.1 A step of the rate
%[text] The body is the angular acceleration $ b\\,\\bar{\\tau}\_x $ behind motors with the lag $ \\tau\_m $. Theory: (3) with all three gains. The dotted line is the first-order lag (4).
rate = control_rate_step(c);
%[text] Compared with the dotted line, the motors delay the start. The integral part makes the response pass the setpoint a little and return slowly.
%%
%[text] ### 6.2 A step of the attitude
%[text] The rate loop is replaced by the first-order lag (4). Theory: (6) and (7).
attitude = control_attitude_step(c);
%[text] The setpoint of the reference model rises smoothly, and the vehicle follows it with the bandwidth $ P\_q $.
%%
%[text] ### 6.3 A small step of the position
%[text] The vehicle takes the wanted attitude and thrust at once. Theory: (9) and (10).
small = control_position_step(c);
%[text] The step is so small that no limit is active. Any overshoot has two sources: the integral part, which has to empty again, and by (2) a ratio of the bandwidths below four.
%%
%[text] ### 6.4 A large step of the position
%[text] The target is so far away that the vehicle reaches its largest speed. From top to bottom: position, speed and acceleration. The red lines are the largest speed and the largest acceleration (14).
large = control_large_step(c);
%[text] If $ P\_v v\_{max} $ is larger than $ a\_{max} $, the vehicle starts with the largest acceleration. It then flies with the largest speed and brakes when it comes near the target. The limit holds for the wanted speed; the integral part can carry the real speed a little beyond it. The size of the step changes only how long it flies at the largest speed.
%%
%[text] ## 7. Range of validity
%[text] The results of section 5 are for small motions about hover. In fast flight the drag of rotors and body adds forces that only the integral part can balance. Real sensors add noise and delay; the delay acts like slower motors and lowers the damping (5). The hover thrust $ \\bar{T}\_h $ has to be right: an error of it changes the gain of the velocity loop in the vertical direction by the same share.
%%
%[text] ## Appendix: where the equations are in the program
%[text:table]
%[text] | Equations | Block of the model | Function |
%[text] | --- | --- | --- |
%[text] | (3), limits of its integral | `flight_stack/rate_loop/mc_rate_control` | [rateControl](matlab:open_project_file('src/+ctrl/rateControl.m')) |
%[text] | (6) to (8) | `flight_stack/attitude_loop/mc_att_control` | [attitudeControl](matlab:open_project_file('src/+ctrl/attitudeControl.m')) |
%[text] | (9) to (12), (15) | `flight_stack/position_loop/mc_pos_control` | [positionControl](matlab:open_project_file('src/+ctrl/positionControl.m')) |
%[text] | (13) | the same | [thrustToAttitude](matlab:open_project_file('src/+ctrl/thrustToAttitude.m')) |
%[text:table]
%[text] The yaw moment passes one more low-pass filter, because the reaction torque of the rotors is slow and noisy. For large rate errors the integral of the rate loop is weakened, so that a fast manoeuvre does not fill it. A direct share of the rate setpoint in the moment request is possible and is left out here.

%[appendix]{"version":"1.0"}
%---
%[metadata:view]
%   data: {"layout":"inline"}
%---
