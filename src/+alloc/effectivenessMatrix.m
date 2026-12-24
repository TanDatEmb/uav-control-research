function B = effectivenessMatrix(p)
%EFFECTIVENESSMATRIX Control effectiveness of the four rotors, 6x4: rows Mx My Mz Fx Fy Fz, columns rotors 0 to 3.
%   B = alloc.effectivenessMatrix(p), p with CA_ROTORn_PX, _PY, _PZ (m), _KM (m, torque per thrust, N m / N), _CT (-) for n = 0 to 3 (PX4 names
%   and units, D27). Mirrors ActuatorEffectivenessRotors::computeEffectivenessMatrix (PX4 v1.18.0): for the thrust
%   axis a = (0, 0, -1) (CA_ROTORn_AX, AY, AZ, fixed for this airframe) and the rotor position r_i in FRD,
%   column i = [CT (r_i x a) - CT KM a; CT a]. Rotor order and spin signs: PX4 order (ADR-0002 D18); KM carries the
%   sign. The columns are in thrust units of CT; the allocator normalisation cancels CT.
%   Error id: alloc:params.
%   Home:
%     order | 60
%     eq | \mathbf{B}_{1:3,i} = C_T^{CA}\,\left(\mathbf{r}_i \times \mathbf{a}\right) - C_T^{CA} K_M\,\mathbf{a}, \qquad \mathbf{B}_{4:6,i} = C_T^{CA}\,\mathbf{a}, \qquad \mathbf{a} = (0, 0, -1)
%     text | One column per rotor i; rows 1 to 3 are the moments Mx My Mz and rows 4 to 6 the forces Fx Fy Fz in FRD. Rotor order and spin signs follow PX4; $K_M$ carries the spin sign. The mixer is the normalised pseudo-inverse of B (alloc.mixMatrix).
%     sym | \mathbf{r}_i | rotor 0 position, x component (y, z follow the same pattern) | m | p.alloc.CA_ROTOR0_PX
%     sym | K_M | rotor 0 moment coefficient (torque per thrust) | m | p.alloc.CA_ROTOR0_KM
%     sym | C_T^{CA} | rotor 0 thrust coefficient of the allocation (PX4 CA_ROTOR0_CT) | 1 | p.alloc.CA_ROTOR0_CT
%   Doc: docs/project_home.m#alloc_effectivenessMatrix
    if ~isstruct(p) || ~isscalar(p)
        error("alloc:params", "p must be a scalar struct.");
    end
    pos = zeros(3, 4);
    km = zeros(1, 4);
    ct = zeros(1, 4);
    if ~isfield(p, "CA_ROTOR0_PX"), error("alloc:params", "p lacks CA_ROTOR0_PX."); end
    pos(1, 1) = finiteScalar(p.CA_ROTOR0_PX, "CA_ROTOR0_PX");
    if ~isfield(p, "CA_ROTOR0_PY"), error("alloc:params", "p lacks CA_ROTOR0_PY."); end
    pos(2, 1) = finiteScalar(p.CA_ROTOR0_PY, "CA_ROTOR0_PY");
    if ~isfield(p, "CA_ROTOR0_PZ"), error("alloc:params", "p lacks CA_ROTOR0_PZ."); end
    pos(3, 1) = finiteScalar(p.CA_ROTOR0_PZ, "CA_ROTOR0_PZ");
    if ~isfield(p, "CA_ROTOR0_KM"), error("alloc:params", "p lacks CA_ROTOR0_KM."); end
    km(1) = finiteScalar(p.CA_ROTOR0_KM, "CA_ROTOR0_KM");
    if ~isfield(p, "CA_ROTOR0_CT"), error("alloc:params", "p lacks CA_ROTOR0_CT."); end
    ct(1) = finiteScalar(p.CA_ROTOR0_CT, "CA_ROTOR0_CT");
    if ~isfield(p, "CA_ROTOR1_PX"), error("alloc:params", "p lacks CA_ROTOR1_PX."); end
    pos(1, 2) = finiteScalar(p.CA_ROTOR1_PX, "CA_ROTOR1_PX");
    if ~isfield(p, "CA_ROTOR1_PY"), error("alloc:params", "p lacks CA_ROTOR1_PY."); end
    pos(2, 2) = finiteScalar(p.CA_ROTOR1_PY, "CA_ROTOR1_PY");
    if ~isfield(p, "CA_ROTOR1_PZ"), error("alloc:params", "p lacks CA_ROTOR1_PZ."); end
    pos(3, 2) = finiteScalar(p.CA_ROTOR1_PZ, "CA_ROTOR1_PZ");
    if ~isfield(p, "CA_ROTOR1_KM"), error("alloc:params", "p lacks CA_ROTOR1_KM."); end
    km(2) = finiteScalar(p.CA_ROTOR1_KM, "CA_ROTOR1_KM");
    if ~isfield(p, "CA_ROTOR1_CT"), error("alloc:params", "p lacks CA_ROTOR1_CT."); end
    ct(2) = finiteScalar(p.CA_ROTOR1_CT, "CA_ROTOR1_CT");
    if ~isfield(p, "CA_ROTOR2_PX"), error("alloc:params", "p lacks CA_ROTOR2_PX."); end
    pos(1, 3) = finiteScalar(p.CA_ROTOR2_PX, "CA_ROTOR2_PX");
    if ~isfield(p, "CA_ROTOR2_PY"), error("alloc:params", "p lacks CA_ROTOR2_PY."); end
    pos(2, 3) = finiteScalar(p.CA_ROTOR2_PY, "CA_ROTOR2_PY");
    if ~isfield(p, "CA_ROTOR2_PZ"), error("alloc:params", "p lacks CA_ROTOR2_PZ."); end
    pos(3, 3) = finiteScalar(p.CA_ROTOR2_PZ, "CA_ROTOR2_PZ");
    if ~isfield(p, "CA_ROTOR2_KM"), error("alloc:params", "p lacks CA_ROTOR2_KM."); end
    km(3) = finiteScalar(p.CA_ROTOR2_KM, "CA_ROTOR2_KM");
    if ~isfield(p, "CA_ROTOR2_CT"), error("alloc:params", "p lacks CA_ROTOR2_CT."); end
    ct(3) = finiteScalar(p.CA_ROTOR2_CT, "CA_ROTOR2_CT");
    if ~isfield(p, "CA_ROTOR3_PX"), error("alloc:params", "p lacks CA_ROTOR3_PX."); end
    pos(1, 4) = finiteScalar(p.CA_ROTOR3_PX, "CA_ROTOR3_PX");
    if ~isfield(p, "CA_ROTOR3_PY"), error("alloc:params", "p lacks CA_ROTOR3_PY."); end
    pos(2, 4) = finiteScalar(p.CA_ROTOR3_PY, "CA_ROTOR3_PY");
    if ~isfield(p, "CA_ROTOR3_PZ"), error("alloc:params", "p lacks CA_ROTOR3_PZ."); end
    pos(3, 4) = finiteScalar(p.CA_ROTOR3_PZ, "CA_ROTOR3_PZ");
    if ~isfield(p, "CA_ROTOR3_KM"), error("alloc:params", "p lacks CA_ROTOR3_KM."); end
    km(4) = finiteScalar(p.CA_ROTOR3_KM, "CA_ROTOR3_KM");
    if ~isfield(p, "CA_ROTOR3_CT"), error("alloc:params", "p lacks CA_ROTOR3_CT."); end
    ct(4) = finiteScalar(p.CA_ROTOR3_CT, "CA_ROTOR3_CT");
    axisA = [0; 0; -1];
    B = zeros(6, 4);
    for i = 1:4
        if abs(ct(i)) < 1.1920929e-07
            error("alloc:params", "The thrust coefficient CT of rotor %d must not be zero.", i - 1);
        end
        B(1:3, i) = ct(i) * cross(pos(:, i), axisA) - ct(i) * km(i) * axisA;
        B(4:6, i) = ct(i) * axisA;
    end
end

function x = finiteScalar(x, name)
    if ~isa(x, "double") || ~isscalar(x) || ~isreal(x) || ~isfinite(x)
        error("alloc:params", "%s must be a finite real double scalar.", name);
    end
end
