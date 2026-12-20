function g = landDetectorParams(p)
%LANDDETECTORPARAMS Validated land detector parameters from the PX4 parameter struct (names verbatim, D27).
%   z_vel_max = min(LNDMC_Z_VEL_MAX, min(MPC_LAND_CRWL, MPC_LAND_SPEED) / 1.2), m/s, as MulticopterLandDetector does.
%   MPC_LAND_CRWL is held fixed at 0.3 by config/px4/px4_param_manifest.m and may be absent from p.
%   Error id: ctrl:params.
    crawl = 0.3;
    if isfield(p, "MPC_LAND_CRWL")
        crawl = pxParam(p, "MPC_LAND_CRWL");
    end
    g = struct("z_vel_max", min(pxParam(p, "LNDMC_Z_VEL_MAX"), min(crawl, pxParam(p, "MPC_LAND_SPEED")) / 1.2), ...
        "xy_vel_max", pxParam(p, "LNDMC_XY_VEL_MAX"), "rot_max", frames.degToRad(pxParam(p, "LNDMC_ROT_MAX")), ...
        "thr_min", pxParam(p, "MPC_THR_MIN"), "thr_hover", pxParam(p, "MPC_THR_HOVER"));
end
