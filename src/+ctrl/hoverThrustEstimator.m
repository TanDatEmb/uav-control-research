function [hover_thrust_estimate, s] = hoverThrustEstimator(lpos, att, thrust_sp, unallocated_thrust, landed, armed, s, p, p_hover_thrust)
%HOVERTHRUSTESTIMATOR Normalised hover thrust from the vertical acceleration (PX4 v1.18.0 mc_hover_thrust_estimator).
%   [hover_thrust_estimate, s] = ctrl.hoverThrustEstimator(lpos, att, thrust_sp, unallocated_thrust, landed, armed, s, ...
%       p, p_hover_thrust); one call is one MulticopterHoverThrustEstimator::Run, for a new lpos (20 ms).
%     lpos                VehicleLocalPosition; timestamp is the time of the call
%     att                 VehicleAttitude
%     thrust_sp           VehicleThrustSetpoint, the latest one
%     unallocated_thrust  3x1, FRD, of the same allocation (ControlAllocatorStatus)
%     landed              logical, from the land detector
%     armed               logical
%     s                   state from ctrl.hoverThrustEstimatorInit, returned updated
%     p                   PX4 parameter MPC_THR_HOVER;  p_hover_thrust  config/ctrl/hover_thrust_params.m
%   hover_thrust_estimate HoverThrustEstimate bus, held between two publications. Use hover_thrust only while valid is true.
%   Level estimator: Kalman filter with the state hover thrust h and the measurement a = g (T / h - 1), a the upward
%   acceleration and T the allocated upward thrust. It runs armed and in the air. valid needs a variance below 0.001 for
%   2 s, and an innovation inside the gate to begin with. When the conditions end, one message with NaN and valid false goes
%   out; disarmed also resets h, its variance and the noise. Level parameter: the output stays as in s.
%   Difference to PX4: dist_bottom is constant 0 here, so "in the air" starts more than 1 m above the height of the last landed
%   tick (PX4: dist_bottom above 1 m). As in PX4 it ends when landed.
%   Without a landed tick the first height counts. unallocated_thrust has no time, so its age is not checked.
%   Error ids: ctrl:input, ctrl:params.
    if p_hover_thrust.level.hover_thrust == ctrl.HoverThrustModel.estimator
        checkInputs(lpos, att, thrust_sp, unallocated_thrust, landed, armed);
        g = hoverThrustParams(p, p_hover_thrust);
        now = lpos.timestamp;
        if landed
            s.in_air = false;
            s.ground_z_m = NaN;
        end
        if now == s.last_us   % no new position: PX4 returns here
            hover_thrust_estimate = s.hover_thrust_estimate;
            return
        end
        if isnan(s.ground_z_m)   % landed, or no height since then
            s.ground_z_m = lpos.z;
        elseif s.ground_z_m - lpos.z > 1
            s.in_air = true;
        end
        dt = elapsed(now, s.last_us);
        s.last_us = now;

        if armed && s.in_air && dt > 0.001 && dt < 1 && isfinite(lpos.az)
            s.hover_var = s.hover_var + g.process_var * dt^2;
            isNew = thrust_sp.timestamp ~= s.thrust_us;
            s.thrust_us = thrust_sp.timestamp;
            if isNew && elapsed(now, thrust_sp.timestamp) < 0.02 && elapsed(now, att.timestamp) < 0.02
                allocated = thrust_sp.xyz - unallocated_thrust;
                if all(isfinite(allocated)) && all(isfinite(att.q))   % a NaN thrust setpoint stops the motors
                    thrust = frames.rotateBodyToWorld(att.q, allocated);
                    % less weight at high speed, where drag and propeller inflow bias the acceleration
                    noiseScale = max([vecNorm([lpos.vx; lpos.vy]) - g.vxy + 1, abs(lpos.vz) - g.vz + 1, 1]);
                    [s, innov, innovVar, testRatio] = fuse(s, -lpos.az, -thrust(3), noiseScale^2, g, dt);
                    valid = s.hover_var < 0.001 && (s.valid.state || testRatio < 1);
                    s.valid = hysteresisStep(s.valid, valid, now);
                    s.hover_thrust_estimate = estimate(now, thrust_sp.timestamp, s.hover, s.hover_var, innov, innovVar, ...
                        testRatio, s.accel_var, s.valid.state);
                end
            end
        else
            wasValid = s.valid.state;
            s.valid = hysteresisStep(s.valid, false, now);
            if ~armed
                s.hover = pxConstrain(g.hover, g.lo, g.hi);
                s.hover_var = g.initial_var;
                s.accel_var = 5;
            end
            if wasValid
                s.hover_thrust_estimate = estimate(now, uint64(0), NaN, NaN, NaN, NaN, NaN, NaN, false);
            end
        end
    end
    hover_thrust_estimate = s.hover_thrust_estimate;
end

function [s, innov, innovVar, testRatio] = fuse(s, accel, thrust, noiseScale, g, dt)
% ZeroOrderHoverThrustEkf::fuseAccZ
    gravity = 9.80665;   % PX4 CONSTANTS_ONE_G, not the gravity of the plant
    H = -gravity * thrust / s.hover^2;
    R = s.accel_var * noiseScale;
    innovVar = max(H * s.hover_var * H + R, R);
    innov = accel - gravity * (thrust / s.hover - 1);
    testRatio = innov^2 / (g.gate^2 * innovVar);
    residual = innov;
    if testRatio < 1
        K = s.hover_var * H / innovVar;
        s.hover = pxConstrain(s.hover + K * innov, g.lo, g.hi);
        s.hover_var = pxConstrain((1 - K * H) * s.hover_var, 1e-10, 1);
        residual = accel - gravity * (thrust / s.hover - 1);
    elseif abs(s.test_ratio_lpf) > 0.2
        s.hover_var = s.hover_var + 1e3 * g.process_var * dt^2;   % rejected for some time: the hover thrust has changed
    end
    alpha = dt / (1 + dt);   % 1 s
    s.residual_lpf = (1 - alpha) * s.residual_lpf + alpha * residual;
    s.test_ratio_lpf = (1 - alpha) * s.test_ratio_lpf + alpha * pxConstrain(sign(innov) * testRatio, -1, 1);
    alpha = dt / (2 + dt);   % 2 s; H is still that of the hover thrust before the update, as in PX4
    s.accel_var = pxConstrain((1 - alpha) * s.accel_var ...
        + alpha * ((residual - s.residual_lpf)^2 + H * s.hover_var * H), 1, 400);
end

function msg = estimate(now, sample, hover, hoverVar, innov, innovVar, testRatio, accelVar, valid)
    msg = struct("timestamp", now, "timestamp_sample", sample, "hover_thrust", hover, "hover_thrust_var", hoverVar, ...
        "accel_innov", innov, "accel_innov_var", innovVar, "accel_innov_test_ratio", testRatio, "accel_noise_var", accelVar, ...
        "valid", valid);
end

function dt = elapsed(now, then)
% Seconds from then to now, rounded to the microsecond so that the limits 1 ms, 20 ms and 1 s compare exactly.
    dt = round((util.timeUsToS(now) - util.timeUsToS(then)) * 1e6) / 1e6;
end

function checkInputs(lpos, att, thrust_sp, unallocated_thrust, landed, armed)
    if ~isstruct(lpos) || ~isfield(lpos, "timestamp") || ~isfield(lpos, "z") || ~isfield(lpos, "vx") || ~isfield(lpos, "vy") ...
            || ~isfield(lpos, "vz") || ~isfield(lpos, "az") || ~isa(lpos.timestamp, "uint64")
        error("ctrl:input", "lpos must be a VehicleLocalPosition struct.");
    end
    if ~isstruct(att) || ~isfield(att, "timestamp") || ~isfield(att, "q") || ~isequal(size(att.q), [4 1]) ...
            || ~isstruct(thrust_sp) || ~isfield(thrust_sp, "timestamp") || ~isfield(thrust_sp, "xyz") ...
            || ~isequal(size(thrust_sp.xyz), [3 1]) || ~isa(thrust_sp.timestamp, "uint64") || ~isa(att.timestamp, "uint64")
        error("ctrl:input", "att and thrust_sp must be their bus structs.");
    end
    if ~isa(unallocated_thrust, "double") || ~isequal(size(unallocated_thrust), [3 1])
        error("ctrl:input", "unallocated_thrust must be a 3x1 double.");
    end
    if ~islogical(landed) || ~isscalar(landed) || ~islogical(armed) || ~isscalar(armed)
        error("ctrl:input", "landed and armed must be logical scalars.");
    end
end
