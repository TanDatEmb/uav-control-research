function [torque_sp, s] = rateControl(rates_sp, rates, angular_accel, landed, sat_pos, sat_neg, s, p, dt)
%RATECONTROL Body-rate PID with anti-windup and yaw torque low-pass (PX4 v1.18.0 mc_rate_control).
%   [torque_sp, s] = ctrl.rateControl(rates_sp, rates, angular_accel, landed, sat_pos, sat_neg, s, p, dt)
%     rates_sp       3x1 rad/s, vehicle_rates_setpoint roll, pitch, yaw
%     rates          3x1 rad/s, vehicle_angular_velocity.xyz (FRD)
%     angular_accel  3x1 rad/s^2, vehicle_angular_velocity.xyz_derivative
%     landed         logical, land detector landed or maybe_landed: the integrator is frozen
%     sat_pos/neg    3x1 logical, from ctrl.saturationFlags (allocator feedback of the previous step)
%     s              state from ctrl.rateControlInit (rate_int 3x1, yaw_torque_filtered), returned updated
%     p              PX4 parameters verbatim (config/ctrl/px4_default_gains.m): MC_{ROLL,PITCH,YAW}RATE_{P,I,D,FF,K},
%                    MC_RR_INT_LIM, MC_PR_INT_LIM, MC_YR_INT_LIM, MC_YAW_TQ_CUTOFF
%     dt             s, clamped to [0.000125, 0.02] as in MulticopterRateControl::Run
%   torque_sp        3x1 normalised torque (vehicle_torque_setpoint.xyz), unitless as in PX4
%   Mirrors RateControl::update and updateIntegral:
%     e = rates_sp - rates;  tau = (K P) e + i - (K D) angular_accel + FF rates_sp   (i from before this step)
%     per axis, if not landed: e is cut to <= 0 under positive saturation and to >= 0 under negative saturation;
%       i <- clamp(i + max(0, 1 - (e / rad(400))^2) (K I) e dt, +-limit).
%   Then the yaw torque passes AlphaFilter (alpha = dt / (tau_f + dt), tau_f = 1 / (2 pi MC_YAW_TQ_CUTOFF); cutoff 0
%   gives alpha = 1) whose state starts at 0. The integrator reset on disarm is the caller's rateControlResetIntegral.
%   Error ids: ctrl:input, ctrl:params.
%   Home:
%     via | rateControlStep
%     order | 50
%     eq | \vec{e} = \vec{\omega}_{sp} - \vec{\omega}
%     eq | \vec{\tau} = K P\,\vec{e} + \vec{i} - K D\,\vec{\alpha} + F\,\vec{\omega}_{sp}
%     eq | \vec{i}^{+} = \mathrm{clamp}\left(\vec{i} + \max\left(0,\; 1 - (e/e_0)^2\right) K I\,e\,\Delta t,\; \pm i_{max}\right)
%     eq | \tau_{yaw}^{+} = \tau_{yaw} + \beta\left(\tau_{yaw,raw} - \tau_{yaw}\right), \qquad \beta = \frac{\Delta t}{\tau_f + \Delta t}, \quad \tau_f = \frac{1}{2\pi f_c}
%     text | The torque is normalised (unit 1) and the rates are in rad/s, so P and F are normalised torque per rad/s, I per rad and D per rad/s^2. Per axis (roll values shown; pitch and yaw use the MC_PITCHRATE_* and MC_YAWRATE_* names). The integrator is frozen when landed and cut by the saturation flags of the allocator. $\vec{\alpha}$ is the angular acceleration; $e_0$ is a fixed scale of the code, not a parameter.
%     sym | P | proportional gain | s/rad | k.gains.MC_ROLLRATE_P
%     sym | I | integral gain | 1/rad | k.gains.MC_ROLLRATE_I
%     sym | D | derivative gain | s^2/rad | k.gains.MC_ROLLRATE_D
%     sym | F | feed-forward gain | s/rad | k.gains.MC_ROLLRATE_FF
%     sym | K | overall gain | 1 | k.gains.MC_ROLLRATE_K
%     sym | i_{max} | integrator limit (normalised torque) | 1 | k.gains.MC_RR_INT_LIM
%     sym | f_c | yaw torque low-pass cutoff | Hz | k.gains.MC_YAW_TQ_CUTOFF
%   Doc: docs/project_home.m#ctrl_rateControl
    checkInputs(rates_sp, rates, angular_accel, landed, sat_pos, sat_neg, s, dt);
    g = rateParams(p);
    dt = min(max(dt, 0.000125), 0.02);

    e = rates_sp - rates;
    torque = g.P .* e + s.rate_int - g.D .* angular_accel + g.FF .* rates_sp;

    if ~landed
        for i = 1:3
            ei = e(i);
            if sat_pos(i)
                ei = min(ei, 0);
            end
            if sat_neg(i)
                ei = max(ei, 0);
            end
            iFactor = ei / frames.degToRad(400);
            iFactor = max(0, 1 - iFactor * iFactor);
            next = s.rate_int(i) + iFactor * g.I(i) * ei * dt;
            if isfinite(next)
                s.rate_int(i) = min(max(next, -g.lim(i)), g.lim(i));
            end
        end
    end

    if g.yaw_cutoff_hz > double(eps("single"))
        tauFilter = 1 / (2 * pi * g.yaw_cutoff_hz);
    else
        tauFilter = 0;
    end
    alpha = dt / (tauFilter + dt);
    s.yaw_torque_filtered = s.yaw_torque_filtered + alpha * (torque(3) - s.yaw_torque_filtered);
    torque(3) = s.yaw_torque_filtered;
    torque_sp = torque;
end

function checkInputs(rates_sp, rates, angular_accel, landed, sat_pos, sat_neg, s, dt)
    vec(rates_sp, "rates_sp");
    vec(rates, "rates");
    vec(angular_accel, "angular_accel");
    if ~islogical(landed) || ~isscalar(landed)
        error("ctrl:input", "landed must be a logical scalar.");
    end
    if ~islogical(sat_pos) || ~isequal(size(sat_pos), [3 1]) || ~islogical(sat_neg) || ~isequal(size(sat_neg), [3 1])
        error("ctrl:input", "sat_pos and sat_neg must be 3x1 logical.");
    end
    if ~isa(dt, "double") || ~isscalar(dt) || ~isreal(dt) || ~isfinite(dt) || ~(dt > 0)
        error("ctrl:input", "dt must be a finite real positive double scalar.");
    end
    if ~isstruct(s) || ~isscalar(s) || ~isfield(s, "rate_int") || ~isfield(s, "yaw_torque_filtered")
        error("ctrl:input", "s must come from ctrl.rateControlInit.");
    end
    vec(s.rate_int, "s.rate_int");
    y = s.yaw_torque_filtered;
    if ~isa(y, "double") || ~isscalar(y) || ~isreal(y) || ~isfinite(y)
        error("ctrl:input", "s.yaw_torque_filtered must be a finite real double scalar.");
    end
end

function vec(x, name)
    if ~isa(x, "double") || ~isreal(x) || ~isequal(size(x), [3 1]) || ~all(isfinite(x))
        error("ctrl:input", "%s must be a finite real 3x1 double.", name);
    end
end
