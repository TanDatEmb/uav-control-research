function krpm = rpmToKrpm(rpm)
%RPMTOKRPM Revolutions per minute to thousands of them, elementwise (AGENTS.md rule 8).
%   krpm = frames.rpmToKrpm(rpm) returns rpm / 1000 for a real double array of any size.
%   Error id: frames:type.
    if ~isa(rpm, "double") || ~isreal(rpm)
        error("frames:type", "rpm must be a real double.");
    end
    krpm = rpm / 1000;
end
