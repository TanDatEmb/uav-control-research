function n = vecNorm(v)
%VECNORM Euclidean length of a small vector, as PX4 Vector::norm (sqrt of the sum of squares), issue #94.
%   MATLAB's norm and the scaled sum of squares that MATLAB Coder generates for it differ by 1 ulp; this form gives the
%   same bits interpreted and compiled. No overflow guard: ctrl vectors are far from the limits of double.
    n = sqrt(sum(v .* v));
end
