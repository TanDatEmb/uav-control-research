function g = hoverThrustParams(p, p_hover_thrust)
%HOVERTHRUSTPARAMS Validated parameters of the hover thrust estimator (names verbatim, D27).
%   lo and hi limit the estimate: MPC_THR_HOVER -/+ HTE_THR_RANGE, themselves limited to [0.1, 0.8] and [0.2, 0.9].
%   Error id: ctrl:params.
    hover = pxParam(p, "MPC_THR_HOVER");
    range = pxParam(p_hover_thrust, "HTE_THR_RANGE");
    g = struct("hover", hover, "lo", pxConstrain(hover - range, 0.1, 0.8), "hi", pxConstrain(hover + range, 0.2, 0.9), ...
        "process_var", pxParam(p_hover_thrust, "HTE_HT_NOISE")^2, "gate", pxParam(p_hover_thrust, "HTE_ACC_GATE"), ...
        "initial_var", pxParam(p_hover_thrust, "HTE_HT_ERR_INIT")^2, "vxy", pxParam(p_hover_thrust, "HTE_VXY_THR"), ...
        "vz", pxParam(p_hover_thrust, "HTE_VZ_THR"));
    if g.gate <= 0
        error("ctrl:params", "HTE_ACC_GATE must be positive.");
    end
end
