function gain = checkFeedbackGain(p_battery, winding_resistance_ohm, esc_efficiency, rotor_count)
%CHECKFEEDBACKGAIN Reject packs whose one-step delayed current makes the bus voltage oscillate and grow (issue #61).
%   gain = power.checkFeedbackGain(p_battery, winding_resistance_ohm, esc_efficiency, rotor_count)
%     p_battery               battery_params (config/power/battery_params.m)
%     winding_resistance_ohm  ohm, > 0, one motor
%     esc_efficiency          1, in (0, 1]; 1 at ESC level governor
%     rotor_count             1, rotors on this pack
%   The battery reads the current of the previous step (ADR-0005 D34). At full duty, away from the current limit, a voltage
%   error comes back after one step multiplied by -gain, gain = R_pack N_rotor / (eta_esc R_m); from 1 on it grows
%   (docs/PLANT_ARCHITECTURE.md 10.4). Call it at setup when the battery is not idealSource and the motor has an electrical
%   model. idealSource gives 0. Error ids: power:feedbackGain, power:params.
    power.batteryStepInit(p_battery);   % checks the pack parameters
    values = {winding_resistance_ohm, esc_efficiency, rotor_count};
    for k = 1:3
        if ~isa(values{k}, "double") || ~isreal(values{k}) || ~isscalar(values{k}) || ~isfinite(values{k}) || values{k} <= 0
            error("power:params", "Winding resistance, ESC efficiency and rotor count must be finite double scalars > 0.");
        end
    end
    if esc_efficiency > 1 || rotor_count ~= floor(rotor_count)
        error("power:params", "The ESC efficiency is at most 1 and the rotor count is an integer.");
    end
    gain = 0;
    if p_battery.level.battery ~= power.BatteryModel.idealSource
        resistance = p_battery.cells_in_series / p_battery.cells_in_parallel * p_battery.ohmic_resistance_cell_ohm ...
            + p_battery.wiring_resistance_ohm;
        gain = resistance * rotor_count / (esc_efficiency * winding_resistance_ohm);
    end
    if gain >= 1
        error("power:feedbackGain", "Pack resistance %.4g ohm gives a feedback gain of %.3g at full duty (must be < 1): " ...
            + "the bus voltage would oscillate from step to step.", resistance, gain);
    end
end
