function y = pxConstrain(v, lo, hi)
%PXCONSTRAIN math::constrain of PX4 as written there: v < lo ? lo : (v > hi ? hi : v).
%   Not min/max: with lo > hi a v below lo gives lo, and NaN passes through.
    if v < lo
        y = lo;
    elseif v > hi
        y = hi;
    else
        y = v;
    end
end
