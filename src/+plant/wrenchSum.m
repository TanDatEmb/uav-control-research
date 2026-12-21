function [force_frd_n, torque_frd_nm] = wrenchSum(rotor_wrench, p_rotor, aero, external)
%WRENCHSUM Total force and moment on the body about the body origin (ADR-0005 D32, D34).
%   [force_frd_n, torque_frd_nm] = plant.wrenchSum(rotor_wrench, p_rotor, aero, external)
%     rotor_wrench  RotorWrench bus (force_frd_n, moment_frd_nm, 3x12; column i acts at hub i)
%     p_rotor       1xN struct array (config/vehicle/rotor_params.m); position_frd_m is hub i from the origin, m FRD
%     aero, external  ExternalWrench buses (force_frd_n, torque_frd_nm at the origin); aero is zero at L0
%   force_frd_n = sum F_i + aero + external (N, FRD); torque_frd_nm = sum (r_i x F_i + M_i) + aero + external (N m, FRD).
%   Only columns 1..N = numel(p_rotor) are read: the NaN padding of the unused slots never reaches the sum.
%   Contact forces are added by plant.rk4Step at every stage, not here. Error id: plant:size.
    n = numel(p_rotor);
    if ~isstruct(p_rotor) || n < 1 || n > 12 || ~isequal(size(rotor_wrench.force_frd_n), [3 12]) ...
            || ~isequal(size(rotor_wrench.moment_frd_nm), [3 12])
        error("plant:size", "p_rotor must hold 1 to 12 rotors and rotor_wrench 3x12 fields.");
    end
    force_frd_n = aero.force_frd_n + external.force_frd_n;
    torque_frd_nm = aero.torque_frd_nm + external.torque_frd_nm;
    for i = 1:n
        f = rotor_wrench.force_frd_n(:, i);
        force_frd_n = force_frd_n + f;
        torque_frd_nm = torque_frd_nm + cross(p_rotor(i).position_frd_m, f) + rotor_wrench.moment_frd_nm(:, i);
    end
end
