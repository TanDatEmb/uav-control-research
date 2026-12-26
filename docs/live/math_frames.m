%[text] # Frames and quaternions
%[text] All other pages use the rotations on this page. The rules are fixed in ADR-0001, and every rotation in the project goes through the functions of `src/+frames/`.
[p, k] = home_setup();
%%
%[text] %[text:anchor:frames] ## The two frames
%[text] - **World, NED:** x to the north, y to the east, z down. A height is a negative z.
%[text] - **Body, FRD:** x to the front, y to the right, z down.
%[text] - The attitude $ q = (w,\\; x,\\; y,\\; z) $ has the scalar part first and turns a body vector into the world. \
%%
%[text] %[text:anchor:rotation] ## Rotating a vector
%[text] Functions: [quatToDcm.m](../../src/+frames/quatToDcm.m), [rotateBodyToWorld.m](../../src/+frames/rotateBodyToWorld.m) and [rotateWorldToBody.m](../../src/+frames/rotateWorldToBody.m).
%[text]{"align":"center"} $ \\vec{v}\_{world} = R(q)\\,\\vec{v}\_{body}, \\qquad \\vec{v}\_{body} = R(q)^T\\,\\vec{v}\_{world} $
%[text] The columns of $ R $ are the body axes, seen from the world:
%[text]{"align":"center"} $ R\_{:,1} = \\left(1 - 2(y^2 + z^2),\\; 2(xy + wz),\\; 2(xz - wy)\\right) $
%[text]{"align":"center"} $ R\_{:,2} = \\left(2(xy - wz),\\; 1 - 2(x^2 + z^2),\\; 2(yz + wx)\\right) $
%[text]{"align":"center"} $ R\_{:,3} = \\left(2(xz + wy),\\; 2(yz - wx),\\; 1 - 2(x^2 + y^2)\\right) $
%[text] ```matlabCodeExample
%[text] % src/+frames/quatToDcm.m
%[text] R = [1 - 2*(y^2 + z^2),  2*(x*y - w*z),      2*(x*z + w*y); ...
%[text]      2*(x*y + w*z),      1 - 2*(x^2 + z^2),  2*(y*z - w*x); ...
%[text]      2*(x*z - w*y),      2*(y*z + w*x),      1 - 2*(x^2 + y^2)];
%[text] ```
%[text] ### Run it: the body axes at a given attitude
%[text] Change the three angles and run the section again.
roll = 20;
pitch = -15;
yaw = 40;
turn = @(axis, angle) frames.quatFromRotationVector(axis * frames.degToRad(angle));
q = frames.quatMultiply(turn([0; 0; 1], yaw), frames.quatMultiply(turn([0; 1; 0], pitch), turn([1; 0; 0], roll)));
angles = frames.radToDeg(frames.quatToEuler(q))'
R = frames.quatToDcm(q);
labels = ["x front", "y right", "z down"];
hold on
for n = 1:3
    quiver3(0, 0, 0, R(1, n), R(2, n), R(3, n), 0, LineWidth=2.5, DisplayName=labels(n))
end
quiver3(zeros(1, 3), zeros(1, 3), zeros(1, 3), [1 0 0], [0 1 0], [0 0 1], 0, "k:", LineWidth=1, DisplayName="World")
set(gca, YDir="reverse", ZDir="reverse")
view(35, 25)
axis equal
xlabel("North")
ylabel("East")
zlabel("Down")
legend(Location="eastoutside")
grid on
%[text] **What the plot shows.** The order is yaw, then pitch, then roll. The function gives back the same three angles.
%%
%[text] %[text:anchor:quaternion_algebra] ## Quaternion algebra
%[text] Functions: [quatMultiply.m](../../src/+frames/quatMultiply.m), [quatConjugate.m](../../src/+frames/quatConjugate.m), [quatCanonical.m](../../src/+frames/quatCanonical.m) and [quatDerivative.m](../../src/+frames/quatDerivative.m). $ \\vec{q} $ is the vector part, $ w $ the scalar part:
%[text]{"align":"center"} $ p \\otimes q = \\left(p\_w q\_w - \\vec{p} \\cdot \\vec{q},\\;\\; p\_w\\vec{q} + q\_w\\vec{p} + \\vec{p} \\times \\vec{q}\\right) $
%[text]{"align":"center"} $ q^{-1} = (w,\\; -\\vec{q}), \\qquad \\dot{q} = \\frac{1}{2}\\,q \\otimes (0,\\; \\vec{\\omega}) $
%[text] $ q $ and $ -q $ are the same attitude. $ \\mathrm{canon}(q) $ picks the one whose first part that is not zero is positive. This is the short way round.
%[text] ```matlabCodeExample
%[text] % src/+frames/quatMultiply.m
%[text] r = [p(1) * q(1) - dot(pv, qv); p(1) * qv + q(1) * pv + cross(pv, qv)];
%[text] ```
%[text] ```matlabCodeExample
%[text] % src/+frames/quatDerivative.m
%[text] dq = 0.5 * frames.quatMultiply(q, [0; omegaBody]);
%[text] ```
%%
%[text] %[text:anchor:build_rotation] ## Building a rotation
%[text] ### From an axis and an angle
%[text] The vector $ \\vec{\\phi} $ points along the axis and its length $ \\phi $ is the angle ([quatFromRotationVector.m](../../src/+frames/quatFromRotationVector.m)):
%[text]{"align":"center"} $ q = \\left(\\cos\\frac{\\phi}{2},\\; \\frac{\\vec{\\phi}}{\\phi}\\sin\\frac{\\phi}{2}\\right) $
%[text] ```matlabCodeExample
%[text] % src/+frames/quatFromRotationVector.m
%[text] q = [cos(angle / 2); v / angle * sin(angle / 2)];
%[text] ```
%[text] ### The shortest rotation from one direction to another
%[text] For the unit vectors $ \\hat{s} $ and $ \\hat{d} $ ([quatFromTwoVectors.m](../../src/+frames/quatFromTwoVectors.m)):
%[text]{"align":"center"} $ q = \\frac{(1 + \\hat{s} \\cdot \\hat{d},\\;\\; \\hat{s} \\times \\hat{d})}{\\left\\|(1 + \\hat{s} \\cdot \\hat{d},\\;\\; \\hat{s} \\times \\hat{d})\\right\\|} $
%[text] When they are opposite, every axis across $ \\hat{s} $ is a shortest way. The code then takes $ \\hat{s} \\times \\hat{e} $, where $ \\hat{e} $ is the coordinate axis that is furthest from $ \\hat{s} $.
%[text] ```matlabCodeExample
%[text] % src/+frames/quatFromTwoVectors.m
%[text] cr = cross(src, dst);
%[text] d = dot(src, dst);
%[text] % ...
%[text] q = [w; cr];
%[text] q = q / norm(q);
%[text] ```
%[text] ### A part of a yaw rotation
%[text] The attitude controller asks only for the share $ c $ of a yaw rotation ([quatScaleYaw.m](../../src/+frames/quatScaleYaw.m)):
%[text]{"align":"center"} $ q\_c = \\left(\\cos(c \\arccos w),\\; 0,\\; 0,\\; \\sin(c \\arcsin z)\\right) $
%[text] ```matlabCodeExample
%[text] % src/+frames/quatScaleYaw.m
%[text] qs = [cos(weight * acos(w)); 0; 0; sin(weight * asin(z))];
%[text] ```
%%
%[text] %[text:anchor:euler] ## Angles for people
%[text] The controllers never use roll, pitch and yaw as a state. They serve for plots and for the heading ([quatToEuler.m](../../src/+frames/quatToEuler.m), [quatToYaw.m](../../src/+frames/quatToYaw.m)):
%[text]{"align":"center"} $ \\phi = \\mathrm{atan2}\\left(2(wx + yz),\\; 1 - 2(x^2 + y^2)\\right), \\qquad \\theta = \\arcsin\\left(2(wy - zx)\\right) $
%[text]{"align":"center"} $ \\psi = \\mathrm{atan2}\\left(2(wz + xy),\\; 1 - 2(y^2 + z^2)\\right) $
%[text] ```matlabCodeExample
%[text] % src/+frames/quatToEuler.m
%[text] roll = atan2(2 * (w .* x + y .* z), 1 - 2 * (x .^ 2 + y .^ 2));
%[text] ```

%[appendix]{"version":"1.0"}
%---
%[metadata:view]
%   data: {"layout":"inline"}
%---
