function [feet, k, c, ramp, groundZ] = validateContactParams(contact)
%VALIDATECONTACTPARAMS Check the ground-contact parameter struct (internal helper).
%   Returns feet [3xN m, FRD], stiffness k [N/m], damping c [N s/m], ramp depth [m], ground_z [m, NED].
%   Error id: plant:contact.
    if ~isstruct(contact) || ~isscalar(contact)
        error("plant:contact", "contact must be a scalar struct.");
    end
    need = ["contact_pos_frd_m", "stiffness_n_m", "damping_n_s_m", "damping_ramp_depth_m", "ground_z_ned_m"];
    for name = need
        if ~isfield(contact, name)
            error("plant:contact", "contact.%s is missing.", name);
        end
    end
    feet = contact.contact_pos_frd_m;
    if ~isa(feet, "double") || ~isreal(feet) || issparse(feet) || ndims(feet) ~= 2 || size(feet, 1) ~= 3 ...
            || size(feet, 2) < 1 || ~all(isfinite(feet), "all")
        error("plant:contact", "contact.contact_pos_frd_m must be a finite real double 3xN matrix with N >= 1.");
    end
    k = scalarField(contact, "stiffness_n_m");
    c = scalarField(contact, "damping_n_s_m");
    ramp = scalarField(contact, "damping_ramp_depth_m");
    groundZ = scalarField(contact, "ground_z_ned_m");
    if ~(k > 0) || ~(c >= 0) || ~(ramp > 0)
        error("plant:contact", "stiffness and damping ramp depth must be positive, damping not negative.");
    end
end

function value = scalarField(contact, name)
    value = contact.(name);
    if ~isa(value, "double") || ~isreal(value) || issparse(value) || ~isscalar(value) || ~isfinite(value)
        error("plant:contact", "contact.%s must be a finite real double scalar.", name);
    end
end
