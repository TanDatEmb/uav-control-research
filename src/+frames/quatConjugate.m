function r = quatConjugate(q)
%QUATCONJUGATE Conjugate [w;-x;-y;-z] of a quaternion (4x1); the inverse when |q| = 1.
    requireQuat(q, "q");
    r = [q(1); -q(2:4)];
end
