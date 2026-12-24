function [rates_sp, s] = attitudeControl(q, q_sp, yawspeed_ff, s, p, dt)
%ATTITUDECONTROL Quaternion attitude P control with reduced-attitude priority, yaw weight and the v1.18 reference model.
%   [rates_sp, s] = ctrl.attitudeControl(q, q_sp, yawspeed_ff, s, p, dt)
%     q             4x1 [w x y z] current attitude, FRD body to NED (vehicle_attitude.q), unit
%     q_sp          4x1 attitude setpoint (vehicle_attitude_setpoint.q_d), normalised here
%     yawspeed_ff   rad/s, world-frame yaw rate feed-forward (yaw_sp_move_rate); NaN counts as 0
%     s             state from ctrl.attitudeControlInit, returned updated
%     p             PX4 parameters verbatim (config/ctrl/px4_default_gains.m): MC_ROLL_P, MC_PITCH_P, MC_YAW_P, MC_YAW_WEIGHT,
%                   MC_{ROLL,PITCH,YAW}RATE_MAX (deg/s), MC_REF_W_N, MC_REF_FF (clamped to [0, 1]), MC_REF_FF_MAX (deg/s;
%                   0 means no limit on the feed-forward, as in PX4)
%     dt            s, clamped to [0.0002, 0.02] as in MulticopterAttitudeControl::Run (4 ms in the attitude group)
%   rates_sp        3x1 rad/s, vehicle_rates_setpoint roll, pitch, yaw
%   Mirrors AttitudeControl::setAttitudeSetpoint, propagateReferenceModel and update (PX4 v1.18.0):
%     a zero or non-finite q_sp (norm < 1e-3) is dropped and the reference is kept; the first valid q_sp snaps the
%     reference (q_ref = q_sp, model state zero); later calls advance the reference by one critically damped second-order
%     step (exact zero-order hold, w = MC_REF_W_N): a = (1 + w dt) e^(-w dt), b = dt e^(-w dt), tangent-space error
%     e = 2 imag(canonical(q_ref^-1 q_sp));
%     then the reduced attitude (tilt first, yaw angle scaled by MC_YAW_WEIGHT, yaw gain divided by it), error
%     e_q = 2 imag(canonical(q^-1 q_d)), rates_sp = P o e_q + R(q^-1 q_ref) omega_command + clamp(MC_REF_FF R(q^-1 q_ref)
%     omega_correction, +-MC_REF_FF_MAX), clamped to the rate limits.
%   canonical() is frames.quatCanonical (PX4 matrix::Quaternion::canonical(): the first component above FLT_EPSILON is
%   made positive), so q and -q give one command, also for a half turn.
%   Difference from PX4: PX4 advances the reference only when a new setpoint arrives (50 Hz position loop, dt = setpoint
%   interval) and holds it between; here it advances at every call (4 ms, the setpoint held). For a constant setpoint both give
%   approximately the same reference at the 20 ms instants (0.0593858 vs 0.0593813 rad at 40 ms for a 0.1 rad step: the
%   model is exact in the error 2 sin(theta / 2), not in theta); the samples in between are smoother here.
%   Error ids: ctrl:input, ctrl:params.
%   Home:
%     order | 40
%     eq | \mathbf{e}_q = 2\,\mathrm{Im}\left(\mathrm{canon}\left(q^{-1} \otimes q_d\right)\right)
%     eq | \vec{\omega}_{sp} = P \circ \mathbf{e}_q + R(q^{-1} q_{ref})\,\vec{\omega}_{cmd} + \mathrm{clamp}\left(K_{ff}\,R(q^{-1} q_{ref})\,\vec{\omega}_{corr},\; \pm\omega_{ff,max}\right)
%     eq | a = (1 + \omega_n\,\Delta t)\,e^{-\omega_n \Delta t}, \qquad b = \Delta t\,e^{-\omega_n \Delta t}
%     text | Reduced attitude control (tilt first, yaw angle scaled by $w_{yaw}$) with the PX4 v1.18 reference model; the result is clamped to the rate limits. The coefficients $a$ and $b$ are the exact step of the critically damped second-order reference.
%     sym | P | attitude P gain (roll) | 1/s | k.gains.MC_ROLL_P
%     sym | w_{yaw} | yaw weight | 1 | k.gains.MC_YAW_WEIGHT
%     sym | \omega_n | reference model natural frequency | rad/s | k.gains.MC_REF_W_N
%     sym | K_{ff} | reference feed-forward gain | 1 | k.gains.MC_REF_FF
%     sym | \omega_{ff,max} | feed-forward limit | deg/s | k.gains.MC_REF_FF_MAX
%     sym | \omega_{max} | roll rate limit | deg/s | k.gains.MC_ROLLRATE_MAX
%   Doc: docs/project_home.m#ctrl_attitudeControl
    checkInputs(q, q_sp, yawspeed_ff, s, dt);
    q = q / vecNorm(q);   % checkInputs allows 1e-3 off unit norm: PX4 inverts with 1/|q|^2, the conjugate needs a unit quaternion
    g = attitudeParams(p);
    dt = min(max(dt, 0.0002), 0.02);

    % setAttitudeSetpoint
    n = vecNorm(q_sp);
    if isfinite(n) && n >= 1e-3
        qd = q_sp / n;
        if s.ref_initialized
            s = propagate(s, qd, yawspeed_ff, dt, g.omega_n);
        else
            s.q_ref = qd;
            s.omega_correction = zeros(3, 1);
            s.omega_command = zeros(3, 1);
            s.ref_initialized = true;
        end
    end

    % update
    qd = s.q_ref;
    eZ = frames.rotateBodyToWorld(q, [0; 0; 1]);
    eZd = frames.rotateBodyToWorld(qd, [0; 0; 1]);
    qdRed = frames.quatFromTwoVectors(eZ, eZd);
    if abs(qdRed(2)) > 1 - 1e-5 || abs(qdRed(3)) > 1 - 1e-5
        qdRed = qd;
    else
        qdRed = frames.quatMultiply(qdRed, q);
    end
    qdDyaw = frames.quatCanonical(frames.quatMultiply(frames.quatConjugate(qdRed), qd));
    qd = frames.quatMultiply(qdRed, frames.quatScaleYaw(qdDyaw, g.yaw_w));
    qe = frames.quatCanonical(frames.quatMultiply(frames.quatConjugate(q), qd));
    eq = 2 * qe(2:4);
    rates_sp = eq .* g.gain;

    qRel = frames.quatMultiply(frames.quatConjugate(q), s.q_ref);
    rates_sp = rates_sp + frames.rotateBodyToWorld(qRel, s.omega_command);
    omegaFf = g.ff_gain * frames.rotateBodyToWorld(qRel, s.omega_correction);
    if g.ff_max > 0
        omegaFf = min(max(omegaFf, -g.ff_max), g.ff_max);
    end
    rates_sp = rates_sp + omegaFf;
    rates_sp = min(max(rates_sp, -g.rate_limit), g.rate_limit);
end

function s = propagate(s, qd, yawspeed, dt, omegaN)
% AttitudeControl::propagateReferenceModel
    kq = omegaN * omegaN;
    qRefInv = frames.quatConjugate(s.q_ref);
    yawAxisBody = frames.rotateBodyToWorld(qRefInv, [0; 0; 1]);   % world yaw axis in the reference body frame
    if isfinite(yawspeed)
        omegaCommand = yawAxisBody * yawspeed;
    else
        omegaCommand = zeros(3, 1);
    end
    qErr = frames.quatCanonical(frames.quatMultiply(qRefInv, qd));
    e = 2 * qErr(2:4);
    wdt = omegaN * dt;
    emt = exp(-wdt);
    a = (1 + wdt) * emt;
    b = dt * emt;
    gamma = kq * dt * emt;
    delta = (1 - wdt) * emt;
    deltaPhi = (1 - a) * e + b * s.omega_correction + omegaCommand * dt;
    s.omega_correction = gamma * e + delta * s.omega_correction;
    if isfinite(yawspeed) && abs(yawspeed) > double(eps("single"))
        s.omega_correction = s.omega_correction - dot(s.omega_correction, yawAxisBody) * yawAxisBody;
    end
    s.omega_command = omegaCommand;
    qRef = frames.quatMultiply(s.q_ref, frames.quatFromRotationVector(deltaPhi));
    s.q_ref = qRef / vecNorm(qRef);
end

function checkInputs(q, q_sp, yawspeed_ff, s, dt)
    if ~isa(q, "double") || ~isreal(q) || ~isequal(size(q), [4 1]) || ~all(isfinite(q)) || abs(norm(q) - 1) > 1e-3
        error("ctrl:input", "q must be a finite real 4x1 unit quaternion.");
    end
    if ~isa(q_sp, "double") || ~isreal(q_sp) || ~isequal(size(q_sp), [4 1])
        error("ctrl:input", "q_sp must be a real 4x1 double.");
    end
    if ~isa(yawspeed_ff, "double") || ~isreal(yawspeed_ff) || ~isscalar(yawspeed_ff) || isinf(yawspeed_ff)
        error("ctrl:input", "yawspeed_ff must be a real double scalar (NaN counts as 0).");
    end
    if ~isa(dt, "double") || ~isscalar(dt) || ~isreal(dt) || ~isfinite(dt) || ~(dt > 0)
        error("ctrl:input", "dt must be a finite real positive double scalar.");
    end
    if ~isstruct(s) || ~isscalar(s) || ~isfield(s, "q_ref") || ~isfield(s, "omega_correction") ...
            || ~isfield(s, "omega_command") || ~isfield(s, "ref_initialized")
        error("ctrl:input", "s must come from ctrl.attitudeControlInit.");
    end
    if ~isa(s.q_ref, "double") || ~isequal(size(s.q_ref), [4 1]) || ~all(isfinite(s.q_ref)) ...
            || ~isreal(s.q_ref) || ~isreal(s.omega_correction) || ~isreal(s.omega_command) ...
            || ~isa(s.omega_correction, "double") || ~isequal(size(s.omega_correction), [3 1]) || ~all(isfinite(s.omega_correction)) ...
            || ~isa(s.omega_command, "double") || ~isequal(size(s.omega_command), [3 1]) || ~all(isfinite(s.omega_command)) ...
            || ~islogical(s.ref_initialized) || ~isscalar(s.ref_initialized)
        error("ctrl:input", "s has a wrong field type or size.");
    end
end
