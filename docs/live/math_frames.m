%[text] # Frames and rotations
%[text] A vehicle that turns needs two frames: one fixed to the ground and one fixed to its body. This chapter defines them, describes the attitude by a unit quaternion and derives the operations that all other chapters use. Section 3 is a form: put in three angles, run the page, and every picture below is drawn for them.
%[text:tableOfContents]{"heading":"Contents"}
%%
%[text] %[text:anchor:frames] ## 1. Conventions
%[text] - The world frame points north, east and down. A height above the ground is a negative $ z $.
%[text] - The body frame points forward, right and down, seen from the vehicle.
%[text] - A rotation is positive when it follows the right hand about its axis. Roll to the right, nose up and a turn to the right are positive.
%[text] - The attitude $ q $ turns a vector from the body frame into the world frame. Its scalar part comes first: $ q = (w,\\,x,\\,y,\\,z) = (w,\\,\\vec{q}) $.
%[text] - All angles in equations are in radians. \
%[text:table]
%[text] | Symbol | Meaning |
%[text] | --- | --- |
%[text] | $ q $, $ q^{-1} $ | attitude as unit quaternion, its inverse |
%[text] | $ R(q) $ | rotation matrix of $ q $ |
%[text] | $ \\varphi $, $ \\theta $, $ \\psi $ | roll, pitch and yaw angle |
%[text] | $ \\hat{n} $, $ \\alpha $ | axis (unit vector) and angle of one rotation |
%[text] | $ \\vec{\\omega}\_b $ | angular velocity in the body frame, rad/s |
%[text] | $ \\otimes $ | product of two quaternions |
%[text:table]
%%
%[text] ## 2. Assumptions
%[text] 1. The world frame is treated as an inertial frame: the earth is flat and does not turn.
%[text] 2. The body is rigid, so one rotation describes the direction of all its parts. \
%%
%[text] ## 3. Parameters: the form
%[text] Three angles in degrees and one angular velocity in radians per second. The angular velocity must not be zero, and the pitch angle has to stay between -90 and 90 degrees.
home_setup();   % puts the functions of the chapter on the path
rollDeg = 20;
pitchDeg = -15;
yawDeg = 40;
rate = [1; 2; 3];    % rad/s, angular velocity in the body frame
q = attitude_from_angles(rollDeg, pitchDeg, yawDeg)
%%
%[text] ## 4. Theory
%[text] ### 4.1 Axis and angle
%[text] Every rotation of a rigid body can be done by one turn through an angle $ \\alpha $ about one axis $ \\hat{n} $. The unit quaternion stores both:
%[text]{"align":"center"} $ q = \\left( \\cos\\frac{\\alpha}{2},\\; \\hat{n}\\,\\sin\\frac{\\alpha}{2} \\right), \\qquad \|q\| = 1 \\qquad (1) $
%[text] A turn by $ \\alpha + 2\\pi $ ends in the same attitude but changes the sign of $ q $. So $ q $ and $ -q $ are the same attitude; the one with a scalar part that is not negative describes the shorter way.
%[text] %[text:anchor:quaternion_algebra] ### 4.2 Two rotations one after the other
%[text] The product of two quaternions is the rotation $ b $ followed by the rotation $ a $, both seen from the world:
%[text]{"align":"center"} $ a \\otimes b = \\left( a\_w b\_w - \\vec{a} \\cdot \\vec{b},\\;\\; a\_w \\vec{b} + b\_w \\vec{a} + \\vec{a} \\times \\vec{b} \\right), \\qquad q^{-1} = (w,\\,-\\vec{q}) \\qquad (2) $
%[text] The cross product makes the order matter: roll after pitch is not pitch after roll.
%[text] %[text:anchor:rotation] ### 4.3 Turning a vector
%[text] A vector is turned from the body into the world frame by
%[text]{"align":"center"} $ (0,\\,\\vec{v}\_{world}) = q \\otimes (0,\\,\\vec{v}\_{body}) \\otimes q^{-1} \\qquad (3) $
%[text] Written out, this is linear in the vector and gives the rotation matrix:
%[text]{"align":"center"} $ \\vec{v}\_{world} = R\\,\\vec{v}\_{body}, \\qquad R = \\left[ \\begin{array}{ccc} 1 - 2(y^2 + z^2) & 2(xy - wz) & 2(xz + wy) \\\\ 2(xy + wz) & 1 - 2(x^2 + z^2) & 2(yz - wx) \\\\ 2(xz - wy) & 2(yz + wx) & 1 - 2(x^2 + y^2) \\end{array} \\right] \\qquad (4) $
%[text] The columns of $ R $ are the axes of the body, seen from the world. The way back uses the transpose, $ \\vec{v}\_{body} = R^T \\vec{v}\_{world} $.
%[text] %[text:anchor:euler] ### 4.4 Roll, pitch and yaw
%[text] The three angles describe the attitude as a turn about the down axis (yaw), then about the new right axis (pitch), then about the new forward axis (roll):
%[text]{"align":"center"} $ q = q\_z(\\psi) \\otimes q\_y(\\theta) \\otimes q\_x(\\varphi) \\qquad (5) $
%[text] Comparing with (4) gives the way back:
%[text]{"align":"center"} $ \\varphi = \\mathrm{atan2}\\left( 2(wx + yz),\\, 1 - 2(x^2 + y^2) \\right), \\quad \\theta = \\arcsin\\left( 2(wy - xz) \\right), \\quad \\psi = \\mathrm{atan2}\\left( 2(wz + xy),\\, 1 - 2(y^2 + z^2) \\right) \\qquad (6) $
%[text] When the nose points straight up or down, roll and yaw turn about the same line and cannot be told apart. This is why the controllers work with $ q $ and use the angles only for display and for the heading.
%[text] ### 4.5 Attitude in motion
%[text] In a short time $ dt $ the body turns by the small angle $ \\vec{\\omega}\_b\\,dt $ about its own axes. With (1) and (2) this gives
%[text]{"align":"center"} $ \\dot{q} = \\frac{1}{2}\\,q \\otimes (0,\\,\\vec{\\omega}\_b) \\qquad (7) $
%[text] For a constant angular velocity the solution is a turn about a fixed axis, with $ q(\\cdot) $ from (1):
%[text]{"align":"center"} $ q(t) = q\_0 \\otimes q(\\vec{\\omega}\_b\\,t) \\qquad (8) $
%[text] %[text:anchor:build_rotation] ### 4.6 The shortest rotation between two directions
%[text] The shortest turn from the direction $ \\hat{s} $ to $ \\hat{d} $ has its axis across both. The half angle in (1) appears by adding one to the scalar product and scaling to unit length:
%[text]{"align":"center"} $ q = \\frac{\\left( 1 + \\hat{s} \\cdot \\hat{d},\\;\\; \\hat{s} \\times \\hat{d} \\right)}{\\left\| \\left( 1 + \\hat{s} \\cdot \\hat{d},\\;\\; \\hat{s} \\times \\hat{d} \\right) \\right\|} \\qquad (9) $
%[text] For opposite directions the axis is not unique, and any axis across $ \\hat{s} $ is a solution.
%[text] ### 4.7 The error between two attitudes
%[text] The turn from the attitude $ q $ to a wanted attitude $ q\_{ref} $, seen from the body, is $ q^{-1} \\otimes q\_{ref} $. With the sign that makes the scalar part not negative, twice its vector part is a convenient measure of the error:
%[text]{"align":"center"} $ \\vec{e} = 2\\,\\mathrm{Im}\\left( q^{-1} \\otimes q\_{ref} \\right) = 2\\,\\hat{n}\\,\\sin\\frac{\\alpha}{2} \\qquad (10) $
%[text] For small errors its length is the angle itself. For large errors it grows more slowly, but it never decreases up to half a turn.
%%
%[text] ## 5. Experiments
%[text] The lines are computed from the equations above, the circles by the functions of the program. An agreement shows that the program follows the conventions of section 1.
%[text] ### 5.1 The axes of the body
%[text] The picture shows the columns of $ R $ for the attitude of the form. The dotted lines are the axes of the world.
axes_of_body(q)
%%
%[text] ### 5.2 Turning at a constant angular velocity
%[text] The attitude of the form turns with the angular velocity of the form. The lines are (8), seen through the angles (6); the circles are the solution of (7) in small steps.
turning = turning_attitude(q, rate);
%[text] In general the angles change unevenly, although the body turns evenly about one axis. Angles are not a good state for calculations.
%%
%[text] ### 5.3 The error for large angles
%[text] The error (10) over the angle between two attitudes, about the axis of the angular velocity of the form.
err = attitude_error(rate);
%[text] Up to about one radian the error is close to the angle. For half a turn it is two instead of $ \\pi $, so a controller that uses it reacts a little more softly to very large errors.
%%
%[text] ## 6. Range of validity
%[text] The equations are exact. Rounding and the finite step of the simulation slowly change the length of $ q $, so the program scales it back to one after each step. The flat earth is a good approximation for flights of a few kilometres.
%%
%[text] ## Appendix: where the equations are in the program
%[text:table]
%[text] | Equations | Function |
%[text] | --- | --- |
%[text] | (1) | [quatFromRotationVector](matlab:open_project_file('src/+frames/quatFromRotationVector.m')), [quatCanonical](matlab:open_project_file('src/+frames/quatCanonical.m')) |
%[text] | (2) | [quatMultiply](matlab:open_project_file('src/+frames/quatMultiply.m')), [quatConjugate](matlab:open_project_file('src/+frames/quatConjugate.m')) |
%[text] | (4) | [quatToDcm](matlab:open_project_file('src/+frames/quatToDcm.m')), [rotateBodyToWorld](matlab:open_project_file('src/+frames/rotateBodyToWorld.m')), [rotateWorldToBody](matlab:open_project_file('src/+frames/rotateWorldToBody.m')) |
%[text] | (6) | [quatToEuler](matlab:open_project_file('src/+frames/quatToEuler.m')), [quatToYaw](matlab:open_project_file('src/+frames/quatToYaw.m')) |
%[text] | (7) | [quatDerivative](matlab:open_project_file('src/+frames/quatDerivative.m')) |
%[text] | (9) | [quatFromTwoVectors](matlab:open_project_file('src/+frames/quatFromTwoVectors.m')) |
%[text:table]

%[appendix]{"version":"1.0"}
%---
%[metadata:view]
%   data: {"layout":"inline"}
%---
