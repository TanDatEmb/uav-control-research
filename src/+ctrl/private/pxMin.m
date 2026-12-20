function y = pxMin(a, b)
%PXMIN math::min of PX4: a < b ? a : b (NaN in a gives b, NaN in b gives NaN).
    if a < b
        y = a;
    else
        y = b;
    end
end
