function [m, I, g] = validateRigidBodyParams(params)
%VALIDATERIGIDBODYPARAMS Validate rigid-body dynamics fields of a parameter struct.
%   [m, I, g] = validateRigidBodyParams(params) checks mass_kg [kg, > 0],
%   inertia_kg_m2 [kg m^2, 3x3 FRD symmetric positive definite], and gravity_m_s2 [m/s^2, >= 0].
%   Error id: plant:params.
    if ~isstruct(params) || ~isscalar(params)
        error("plant:params", "params must be a scalar struct.");
    end
    if ~isfield(params, "mass_kg") || ~isfield(params, "inertia_kg_m2") || ~isfield(params, "gravity_m_s2")
        error("plant:params", "params must contain mass_kg, inertia_kg_m2, and gravity_m_s2.");
    end

    m = params.mass_kg;
    if ~isa(m, "double") || ~isreal(m) || issparse(m) || ~isscalar(m) || ~isfinite(m) || ~(m > 0)
        error("plant:params", "params.mass_kg must be a finite real positive scalar double.");
    end

    g = params.gravity_m_s2;
    if ~isa(g, "double") || ~isreal(g) || issparse(g) || ~isscalar(g) || ~isfinite(g) || ~(g >= 0)
        error("plant:params", "params.gravity_m_s2 must be a finite real non-negative scalar double.");
    end

    I = params.inertia_kg_m2;
    if ~isa(I, "double") || ~isreal(I) || issparse(I) || ~isequal(size(I), [3 3]) || ~all(isfinite(I), "all")
        error("plant:params", "params.inertia_kg_m2 must be a finite real double 3x3 matrix.");
    end
    if ~isequal(I, I') && norm(I - I') > 8 * eps * norm(I)
        error("plant:params", "params.inertia_kg_m2 must be symmetric within 8 eps relative to its norm.");
    end
    I = 0.5 * I + 0.5 * I';   % the symmetric matrix that was checked is the one used (no overflow, unlike 0.5*(I+I'))
    [~, flag] = chol(I);
    if flag ~= 0
        error("plant:params", "params.inertia_kg_m2 must be positive definite.");
    end
end
