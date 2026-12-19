function s = timeUsToS(us)
%TIMEUSTOS Convert microseconds (uint64, as on the ICD buses) to seconds (double).
%   s = util.timeUsToS(us) returns double(us) / 1e6, the nearest double to the exact value. Together with
%   util.timeSToUs this is the only place where bus timestamps meet arithmetic: uint64 subtraction saturates at 0
%   (an earlier time minus a later one gives 0, not a negative number) and uint64 mixed with double rounds, so
%   differences are taken on the seconds. Exact for every microsecond up to 2^53 (285 years). Shape is kept.
%   Error id: util:type (not a uint64).
    if ~isa(us, "uint64")
        error("util:type", "Time in microseconds must be a uint64 (bus timestamps are uint64).");
    end
    s = double(us) / 1e6;
end
