function rpm = radPerSecToRpm(rad_s)
%RADPERSECTORPM Angular speed in rad/s to revolutions per minute, elementwise (AGENTS.md rule 8).
%   rpm = frames.radPerSecToRpm(rad_s) returns rad_s * 30 / pi for a real double array of any size.
%   Error id: frames:type.
    if ~isa(rad_s, "double") || ~isreal(rad_s)
        error("frames:type", "rad_s must be a real double.");
    end
    rpm = rad_s * (30 / pi);
end
