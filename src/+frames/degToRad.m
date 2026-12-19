function rad = degToRad(deg)
%DEGTORAD Degrees to radians, elementwise (the one place unit conversions of angles live, AGENTS.md rule 8).
%   rad = frames.degToRad(deg) returns deg * pi / 180 for a real double array of any size.
%   Error id: frames:type.
    if ~isa(deg, "double") || ~isreal(deg)
        error("frames:type", "deg must be a real double.");
    end
    rad = deg * (pi / 180);
end
