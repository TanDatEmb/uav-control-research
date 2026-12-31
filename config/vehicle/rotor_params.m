function entries = rotor_params(motor_configuration, overrides)
%ROTOR_PARAMS Rotor-group parameters at L0 (two dictionary entries: p_rotor, p_propulsion), ADR-0005 D33, D37, D38.
%   entries = rotor_params() uses config/vehicle/motor_params.m, rotor_params("motor_params_lag_35ms") (or "motor_params_lag_65ms", #357) the motor values of that
%   file of the same folder: time constants, winding resistance and command delay (#353); all other values stay the same.
%   rotor_params(file, overrides) replaces time_constant_up_s, time_constant_down_s, esc_current_max_a, arm_length_m and motor_thrust_coeff_n_s2
%   (struct, optional fields; the last two as in rigid_body_params). Hub positions, k_F, k_Q, the motor L1 calibration, the blade and the
%   table follow from them. Error id rotor_params:override: another name, or a k_F so high that the blade model has no profile drag left.
%   command_delay_s is the transport delay of the speed command to the ESC (propulsion.commandLinkStep), 0 by default.
%   p_rotor: 1xN struct array, N = CA_ROTOR_COUNT (4), one element per rotor in PX4 order (ADR-0002 D18). Hub position
%   and spin come from rigid_body_params (the PX4-gazebo-models bb0b9cf9 x500 SDF values), never typed here and not
%   from the PX4 allocation profile (its PX/PY/KM differ). axis_frd is the unit thrust axis, up = FRD -z. The four
%   scales are per-rotor fault and test knobs (docs/PLANT_ARCHITECTURE.md section 5), all 1 at L0.
%   p_propulsion (non-tunable): fidelity levels (L0), the logical feature switches (false at L0), and the shared
%   constants of propulsion.rotorStep from motor_params and rigid_body_params; k_Q = k_F * momentConstant is computed.
%   Propeller L1 (gzFull, #59) coefficients: PX4-gazebo-models bb0b9cf9 models/x500/model.sdf, rotorDragCoefficient and
%   rollingMomentCoefficient, the same for the four rotors; not read at L0.
%   Propeller L2 (bemt, #60) blade: radius from the gz mesh scale; solidity (2 blades, chord 20 mm at 0.75 R), lift slope
%   and induced power factor are ASSUMED (docs/PLANT_ARCHITECTURE.md 7.2 L2); pitch and profile drag follow from k_F and
%   k_Q, so hover at 1.225 kg/m^3 equals L0.
%   Motor L1 and ESC L1 (#86) motor: assumed values of the Holybro 2216 KV920 class (docs/PLANT_ARCHITECTURE.md 7.3, 7.4);
%   the governor gains follow from them, the hover speed and the gz time constant. Not read at L0.
%   Propeller advanceRatioTable (#155): C_T(J), C_P(J) computed from the same blade data, an ESTIMATE until measured tables
%   replace it (#137). Rows from J = -0.08 (validity of bemt in descent: -0.085) to 0.30 (thrust 5 % of hover); with another k_F the
%   rows keep the same share of the hover inflow (J < 0) and of the pitch (J > 0), so both ends mean the same.
%   Imbalance (#153, switch imbalance): mass of the gz propeller, eccentricity of balance grade G 6.3 (ISO 21940-11, ASSUMED)
%   at the fixed reference speed 769.4 rad/s (hover); the phases are a golden angle apart (ASSUMED) so that the four forces do not cancel.
    if nargin < 1, motor_configuration = "motor_params"; end
    if nargin < 2, overrides = struct(); end   % time_constant_up_s, time_constant_down_s, esc_current_max_a (vehicle panel, #355)
    motor = struct("command_delay_s", 0, ...         % s
        "winding_resistance_ohm", 0.10);             % ohm, assumed
    if ~(ischar(motor_configuration) || isstring(motor_configuration)) || ~isscalar(string(motor_configuration)) ...
            || ~any(string(motor_configuration) == ["motor_params", "motor_params_lag_35ms", "motor_params_lag_65ms"])
        error("rotor_params:motor", "The motor file must be motor_params, motor_params_lag_35ms or motor_params_lag_65ms.");
    end
    chosen = feval(motor_configuration).(motor_configuration);
    for name = string(fieldnames(chosen))'
        motor.(name) = chosen.(name);
    end
    escCurrent = 20;   % A, assumed
    body = struct();
    for name = string(fieldnames(overrides))'
        if name == "esc_current_max_a"
            escCurrent = overrides.(name);
        elseif any(name == ["time_constant_up_s", "time_constant_down_s"])
            motor.(name) = overrides.(name);
        elseif any(name == ["arm_length_m", "motor_thrust_coeff_n_s2"])
            body.(name) = overrides.(name);
        else
            error("rotor_params:override", "%s cannot be overridden.", name);
        end
    end
    rb = rigid_body_params(body).rigid_body_params;
    n = size(rb.motor_pos_frd_m, 2);
    pRotor = repmat(struct("position_frd_m", zeros(3, 1), "spin_dir", 1, "axis_frd", [0; 0; -1], ...
        "thrust_scale", 1, "torque_scale", 1, "time_constant_scale", 1, "omega_max_scale", 1, ...
        "imbalance_mass_kg", 0.016077, ...            % kg, PX4-gazebo-models x500 rotor link
        "imbalance_radius_m", 6.3e-3 / 769.4, ...     % m, 6.3 mm/s over the hover speed 769.4 rad/s
        "imbalance_phase_rad", 0), 1, n);
    for i = 1:n
        pRotor(i).position_frd_m = rb.motor_pos_frd_m(:, i);   % m, hub i from the body origin, FRD
        pRotor(i).spin_dir = rb.motor_spin_dir(i);             % +1 CCW, -1 CW seen from above
        pRotor(i).imbalance_phase_rad = mod(2.4 * (i - 1), 2 * pi);   % rad
    end
    entries.p_rotor = pRotor;
    kF = rb.motor_thrust_coeff_n_s2;
    kQ = rb.motor_thrust_coeff_n_s2 * rb.yaw_torque_per_thrust_m;
    referenceDensity = 1.225;    % kg/m^3, density at which k_F and k_Q hold (ISA sea level)
    radius = 0.1397;             % m, 11 inch propeller
    solidity = 0.0911;           % -, assumed
    liftSlope = 5.7;             % 1/rad, assumed
    inducedPowerFactor = 1.15;   % -, assumed
    hoverSpeed = sqrt(rb.mass_kg * rb.gravity_m_s2 / (n * kF));   % rad/s
    nominalVoltage = 14.8;       % V, voltage of the gain design (4S, as config/power/power_params.m)
    bellInertia = 0.030 * 0.0135^2;   % kg m^2, 30 g motor bell as a thin shell of 13.5 mm radius, assumed
    motorData = struct( ...
        "motor_kv_rpm_v", 920, ...                   % rpm/V, assumed
        "winding_resistance_ohm", motor.winding_resistance_ohm, ...   % ohm
        "no_load_current_a", 0.4, ...                % A, assumed
        "rotor_inertia_kg_m2", 2.649858234714004e-05 + bellInertia, ...   % kg m^2, gz rotor Izz (rigid_body_params) + bell
        "esc_current_max_a", escCurrent, ...          % A, assumed
        "esc_brake_current_max_a", 20, ...           % A, assumed
        "esc_braking", true);                        % assumed
    blade = propulsion.bemtCalibration(kF, kQ, referenceDensity, radius, solidity, liftSlope, inducedPowerFactor);
    if blade.profile_drag_coeff <= 0
        error("rotor_params:override", "The thrust constant %.4g N s^2/rad^2 is too high for this propeller: the blade model has no profile drag left.", kF);
    end
    default = rigid_body_params().rigid_body_params.motor_thrust_coeff_n_s2;
    default = propulsion.bemtCalibration(default, default * rb.yaw_torque_per_thrust_m, referenceDensity, radius, solidity, liftSlope, inducedPowerFactor);
    advanceRatio = 0.02 * [(-4:-1)' * (blade.hover_inflow_ratio / default.hover_inflow_ratio); (0:15)' * (blade.pitch_75_rad / default.pitch_75_rad)];
    entries.p_propulsion = struct( ...
        "level", struct("propeller", propulsion.PropellerModel.gzHover, "motor", propulsion.MotorModel.gzLag, ...
            "esc", propulsion.EscModel.passThrough, "rotor_body", propulsion.RotorBodyModel.reactionOnly), ...
        "ground_effect", false, "vortex_ring", false, "imbalance", false, ...
        "winding_inductance", false, "winding_temperature", false, ...
        "command_delay_s", motor.command_delay_s, ...                % s, transport delay to the ESC
        "time_constant_up_s", motor.time_constant_up_s, ...          % s
        "time_constant_down_s", motor.time_constant_down_s, ...      % s
        "SIM_GZ_EC_MAX", motor.SIM_GZ_EC_MAX, ...                    % rad/s, rotor speed limit (PX4 name, D27)
        "motor_thrust_coeff_n_s2", kF, ...   % N s^2/rad^2, k_F
        "rotor_moment_coeff_nm_s2", kQ, ...   % N m s^2/rad^2, k_Q
        "rotor_drag_coeff_n_s2_m", 8.06428e-5, ...                   % N s^2/(rad m), k_H (drag per rad/s and m/s)
        "rolling_moment_coeff_nm_s2_m", 1e-6, ...                    % N m s^2/(rad m), k_roll (moment per rad/s and m/s)
        "blade", blade, ...
        "advance_ratio_table", propulsion.bemtCoefficientTable(blade, advanceRatio), ...
        "motor", propulsion.escMotorCalibration(motorData, kQ, hoverSpeed, motor.time_constant_up_s, nominalVoltage));
end
