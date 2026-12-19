function y = pxMax(a, b)
%PXMAX math::max of PX4: a > b ? a : b (NaN in a gives b, NaN in b gives NaN).
    if a > b
        y = a;
    else
        y = b;
    end
end
