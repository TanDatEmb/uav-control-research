function p = withRotorAxes(p, axis_frd)
%WITHROTORAXES Declares the thrust axes of the rotors to the allocator: CA_ROTORn_AX, _AY, _AZ (issue #359).
%   p = alloc.withRotorAxes(p, axis_frd) puts column n + 1 of axis_frd (3x4, body FRD, propulsion.motorAxes) into the
%   parameters of rotor n. alloc.effectivenessMatrix checks and normalises them.
%   Error id: alloc:params.
    if ~isstruct(p) || ~isscalar(p)
        error("alloc:params", "p must be a scalar struct.");
    end
    if ~isa(axis_frd, "double") || ~isequal(size(axis_frd), [3 4])
        error("alloc:params", "axis_frd must be a 3x4 double.");
    end
    names = ["CA_ROTOR0_AX", "CA_ROTOR1_AX", "CA_ROTOR2_AX", "CA_ROTOR3_AX"; ...
        "CA_ROTOR0_AY", "CA_ROTOR1_AY", "CA_ROTOR2_AY", "CA_ROTOR3_AY"; ...
        "CA_ROTOR0_AZ", "CA_ROTOR1_AZ", "CA_ROTOR2_AZ", "CA_ROTOR3_AZ"];
    for k = 1:numel(names)
        p.(names(k)) = axis_frd(k);
    end
end
