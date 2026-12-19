function us = timeSToUs(s)
%TIMESTOUS Convert seconds (double) to microseconds (uint64, as on the ICD buses), rounded to the nearest.
%   us = util.timeSToUs(s) returns uint64(round(s * 1e6)). Every point of a grid of whole microseconds, such as the
%   250 us base step, survives util.timeUsToS and back exactly. Shape is kept.
%   Error ids: util:type (not a double), util:range (negative, NaN, Inf, or above 2^53 microseconds, where a double
%   no longer holds every microsecond).
    if ~isa(s, "double") || ~isreal(s)
        error("util:type", "Time in seconds must be a real double.");
    end
    micro = s * 1e6;
    if ~all(isfinite(micro(:))) || any(micro(:) < 0) || any(micro(:) > 2^53)
        error("util:range", "Time must be finite, not negative and at most 2^53 microseconds.");
    end
    us = uint64(round(micro));
end
