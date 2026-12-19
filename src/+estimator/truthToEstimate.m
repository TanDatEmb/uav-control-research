function [est, s] = truthToEstimate(gt, s, p, dt)
%TRUTHTOESTIMATE Ideal estimator: the *_groundtruth topics become the estimate topics (ADR-0004, ICD rev 2).
%   [est, s] = estimator.truthToEstimate(gt, s, p, dt)
%     gt  struct: vehicle_local_position_groundtruth, vehicle_attitude_groundtruth,
%         vehicle_angular_velocity_groundtruth (VehicleLocalPosition, VehicleAttitude, VehicleAngularVelocity buses)
%     s   state from estimator.truthToEstimateInit, returned updated
%     p   struct: gyro_filter_on (logical), IMU_GYRO_CUTOFF and IMU_DGYRO_CUTOFF (Hz), gravity_m_s2 (m/s^2, NED +z)
%     dt  s, estimator period (0.002 s: vehicle_angular_velocity rate group), > 0
%   est struct: vehicle_local_position, vehicle_attitude, vehicle_angular_velocity, vehicle_acceleration
%   (buses of the same names as their types). This is the only function outside +eval and +plant that reads a
%   groundtruth topic (AGENTS.md rule 7; tools/check.m enforces it). No noise, bias or delay.
%
%   Position, velocity, attitude and acceleration are copied; z_deriv = vz; the valid flags are true; the distance
%   to the ground is constant (no range sensor). vehicle_acceleration is the specific force the IMU would measure,
%   f = R^T (a - g), in FRD with g = (0, 0, +gravity_m_s2) in NED, so (0, 0, -g) at rest. The velocity-derivative
%   filter MPC_VELD_LP belongs to the controller, not here.
%
%   With p.gyro_filter_on the rates and the angular acceleration go through the filters of PX4 v1.18.0
%   sensors/vehicle_angular_velocity: a second-order low-pass (math::LowPassFilter2p, Direct Form II, bilinear with
%   prewarp) at IMU_GYRO_CUTOFF on xyz, and a first-order AlphaFilter (alpha = dt / (tau + dt), tau = 1 / (2 pi fc))
%   at IMU_DGYRO_CUTOFF on xyz_derivative. Both reset to the first sample. A cutoff <= 0 or >= fs/2 disables that
%   filter as in PX4. With the filter off the estimate equals the truth bit for bit.
%   Error ids: estimator:input, estimator:params.
    checkInputs(gt, s, p, dt);
    lp = gt.vehicle_local_position_groundtruth;
    att = gt.vehicle_attitude_groundtruth;
    av = gt.vehicle_angular_velocity_groundtruth;
    rates = av.xyz(:);
    rateDerivative = av.xyz_derivative(:);
    fs = 1 / dt;

    if p.gyro_filter_on
        [b, a, rateOn] = lowPass2Coefficients(fs, p.IMU_GYRO_CUTOFF);
        [alpha, accelOn] = alphaCoefficient(fs, p.IMU_DGYRO_CUTOFF);
        if ~s.initialized
            % LowPassFilter2p::reset: both delay elements at input / (1 + a1 + a2), so the output is the input.
            s.rate_d1 = rates / (1 + a(1) + a(2));
            s.rate_d2 = s.rate_d1;
            s.accel = rateDerivative;   % AlphaFilter::reset
            s.initialized = true;
        end
        if rateOn
            d0 = rates - s.rate_d1 * a(1) - s.rate_d2 * a(2);
            rates = d0 * b(1) + s.rate_d1 * b(2) + s.rate_d2 * b(3);
            s.rate_d2 = s.rate_d1;
            s.rate_d1 = d0;
        end
        if accelOn
            s.accel = s.accel + alpha * (rateDerivative - s.accel);
            rateDerivative = s.accel;
        end
    end

    gz = [0; 0; p.gravity_m_s2];
    aWorld = [lp.ax; lp.ay; lp.az];
    f = frames.rotateWorldToBody(att.q(:), aWorld - gz);

    est = struct();
    est.vehicle_local_position = struct( ...
        "timestamp", lp.timestamp, "timestamp_sample", lp.timestamp_sample, ...
        "xy_valid", true, "z_valid", true, "v_xy_valid", true, "v_z_valid", true, ...
        "x", lp.x, "y", lp.y, "z", lp.z, "vx", lp.vx, "vy", lp.vy, "vz", lp.vz, "z_deriv", lp.vz, ...
        "ax", lp.ax, "ay", lp.ay, "az", lp.az, "heading", lp.heading, ...
        "dist_bottom_valid", false, "dist_bottom", 0, "dist_bottom_sensor_bitfield", uint8(0));
    est.vehicle_attitude = struct( ...
        "timestamp", att.timestamp, "timestamp_sample", att.timestamp_sample, "q", att.q(:));
    est.vehicle_angular_velocity = struct( ...
        "timestamp", av.timestamp, "timestamp_sample", av.timestamp_sample, ...
        "xyz", rates, "xyz_derivative", rateDerivative);
    est.vehicle_acceleration = struct( ...
        "timestamp", lp.timestamp, "timestamp_sample", lp.timestamp_sample, "xyz", f);
end

function [b, a, on] = lowPass2Coefficients(fs, cutoff)
% math::LowPassFilter2p::set_cutoff_frequency (PX4 v1.18.0); coefficients normalised by a0.
    b = [1; 0; 0];
    a = [0; 0];
    on = cutoff > 0 && cutoff < fs / 2;
    if on
        fc = max(cutoff, fs * 0.001);
        ohm = tan(pi / (fs / fc));
        c = 1 + 2 * cos(pi / 4) * ohm + ohm * ohm;
        b0 = ohm * ohm / c;
        b = [b0; 2 * b0; b0];
        a = [2 * (ohm * ohm - 1) / c; (1 - 2 * cos(pi / 4) * ohm + ohm * ohm) / c];
    end
end

function [alpha, on] = alphaCoefficient(fs, cutoff)
% AlphaFilter::setCutoffFreq (PX4 v1.18.0): time constant 1 / (2 pi fc), alpha = dt / (tau + dt).
    on = cutoff > 0 && cutoff < fs / 2;
    alpha = 1;
    if on
        alpha = (1 / fs) / (1 / (2 * pi * cutoff) + 1 / fs);
    end
end

function checkInputs(gt, s, p, dt)
    if ~isstruct(gt) || ~isfield(gt, "vehicle_local_position_groundtruth") ...
            || ~isfield(gt, "vehicle_attitude_groundtruth") || ~isfield(gt, "vehicle_angular_velocity_groundtruth")
        error("estimator:input", "gt must hold the three *_groundtruth topics.");
    end
    if ~isstruct(s) || ~isfield(s, "initialized")
        error("estimator:input", "s must come from estimator.truthToEstimateInit.");
    end
    if ~isscalar(dt) || ~isa(dt, "double") || ~isfinite(dt) || dt <= 0
        error("estimator:params", "dt must be a finite positive double scalar.");
    end
    if ~isstruct(p) || ~isfield(p, "gyro_filter_on") || ~islogical(p.gyro_filter_on) || ~isscalar(p.gyro_filter_on) ...
            || ~isfield(p, "IMU_GYRO_CUTOFF") || ~isfield(p, "IMU_DGYRO_CUTOFF") || ~isfield(p, "gravity_m_s2")
        error("estimator:params", "p needs gyro_filter_on (logical), IMU_GYRO_CUTOFF, IMU_DGYRO_CUTOFF, gravity_m_s2.");
    end
    if ~isFiniteRealScalar(p.IMU_GYRO_CUTOFF) || ~isFiniteRealScalar(p.IMU_DGYRO_CUTOFF) ...
            || ~isFiniteRealScalar(p.gravity_m_s2) || p.gravity_m_s2 <= 0
        error("estimator:params", "IMU_GYRO_CUTOFF, IMU_DGYRO_CUTOFF and gravity_m_s2 must be finite real double scalars, gravity > 0.");
    end
end

function ok = isFiniteRealScalar(x)
    ok = isa(x, "double") && isscalar(x) && isreal(x) && isfinite(x);
end
