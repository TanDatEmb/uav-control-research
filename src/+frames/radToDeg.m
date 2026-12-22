function deg = radToDeg(rad)
%RADTODEG Radians to degrees, elementwise (the one place unit conversions of angles live, AGENTS.md rule 8).
%   deg = frames.radToDeg(rad) returns rad * 180 / pi for a real double array of any size.
%   Error id: frames:type.
    if ~isa(rad, "double") || ~isreal(rad)
        error("frames:type", "rad must be a real double.");
    end
    deg = rad * (180 / pi);
end
