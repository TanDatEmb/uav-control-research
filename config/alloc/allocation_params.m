function entries = allocation_params()
%ALLOCATION_PARAMS Control-allocation parameters that do not depend on the profile (one dictionary entry).
%   PX4 parameter names and units verbatim (D27). Source: PX4-Autopilot v1.18.0,
%   src/modules/control_allocator/module.yaml (defaults) and ROMFS/px4fmu_common/init.d-posix/airframes/4001_gz_x500.
%   Rotor position (PX, PY, PZ) and moment ratio (KM) differ between the two profiles and live in config/profiles/;
%   MC_AIRMODE is in src/lib/mixer_module/params.yaml (default 0); the model takes it as the level p.alloc.level.airmode.
%   CA_AIRFRAME, CA_ROTOR_COUNT, CA_R_REV and CA_METHOD are fixed (config/px4/px4_param_manifest.m) and not repeated here.
%   The thrust axes CA_ROTORn_AX/AY/AZ are upright here (PX4 defaults); alloc.withRotorAxes puts in those of tilted motors (#359).
%   Rotor order is the PX4 order: rotor 0 front right, 1 rear left, 2 front left, 3 rear right (ADR-0002 D18).
    p = struct();
    for n = 0:3
        p.(sprintf("CA_ROTOR%d_AX", n)) = 0;     % -, thrust axis in body FRD, default
        p.(sprintf("CA_ROTOR%d_AY", n)) = 0;     % -
        p.(sprintf("CA_ROTOR%d_AZ", n)) = -1;    % -
        p.(sprintf("CA_ROTOR%d_CT", n)) = 6.5;   % thrust coefficient, default; cancels after the allocator normalisation
    end
    p.MC_AIRMODE = 0;   % 0 off, 1 roll and pitch, 2 roll, pitch and yaw (alloc.Airmode)
    entries.allocation_params = p;
end
