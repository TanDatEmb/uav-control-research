function cp = validateContactParams(contact)
%VALIDATECONTACTPARAMS Check the ground-contact parameter struct (internal helper).
%   Returns a struct with feet [3xN m, FRD], k stiffness [N/m], c damping [N s/m], ramp depth [m],
%   groundZ [m, NED], mu friction coefficient [-] and vs friction regularisation speed [m/s].
%   Friction is optional: friction_coefficient and friction_regularization_speed_m_s come as a pair;
%   without them mu = 0 (frictionless). Error id: plant:contact.
    if ~isstruct(contact) || ~isscalar(contact)
        error("plant:contact", "contact must be a scalar struct.");
    end
    need = {'contact_pos_frd_m', 'stiffness_n_m', 'damping_n_s_m', 'damping_ramp_depth_m', 'ground_z_ned_m'};
    for i = 1:numel(need)
        if ~isfield(contact, need{i})
            error("plant:contact", "contact.%s is missing.", need{i});
        end
    end
    feet = zeros(3, 1);
    coder.varsize("feet", [3 Inf], [0 1]);   % N feet, unknown at code generation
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
    hasMu = isfield(contact, "friction_coefficient");
    hasVs = isfield(contact, "friction_regularization_speed_m_s");
    if hasMu ~= hasVs
        error("plant:contact", "friction_coefficient and friction_regularization_speed_m_s must be given together.");
    end
    mu = 0;
    vs = 1;
    if hasMu
        mu = scalarField(contact, "friction_coefficient");
        vs = scalarField(contact, "friction_regularization_speed_m_s");
        if ~(mu >= 0) || ~(vs > 0)
            error("plant:contact", "friction coefficient must not be negative and the regularisation speed must be positive.");
        end
    end
    cp = struct("feet", feet, "k", k, "c", c, "ramp", ramp, "groundZ", groundZ, "mu", mu, "vs", vs);
end

function value = scalarField(contact, name)
    value = contact.(name);
    if ~isa(value, "double") || ~isreal(value) || issparse(value) || ~isscalar(value) || ~isfinite(value)
        error("plant:contact", "contact.%s must be a finite real double scalar.", name);
    end
end
