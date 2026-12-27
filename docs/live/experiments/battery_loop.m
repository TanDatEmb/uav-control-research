function result = battery_loop(p)
%BATTERY_LOOP Experiment 4 of docs/live/math_battery.m: an error of the voltage in the loop with the motors; p from battery_data.
%   Battery of level 1 and motors at full duty and constant speed, functions of the program, current of the step before.
%   Fields: step, error, theory (V, equation (12)).
    r = battery_results(p);
    b = p.battery_params;
    b.level.battery = power.BatteryModel.rint;
    s = power.batteryStepInit(b);
    motor = struct("torque_constant_nm_a", p.motor_constant, "winding_resistance_ohm", p.motor_resistance_ohm, "esc_braking", true);
    induced = 0.5 * r.voltage;   % V, K_t omega
    balance = (r.voltage + r.loop * induced) / (1 + r.loop);
    step = 0:12;
    voltage = balance + 0.01 * balance;
    result = struct("step", step, "error", zeros(size(step)), "theory", 0.01 * balance * (-r.loop).^step);
    for n = 1:numel(step)
        result.error(n) = voltage - balance;
        [~, current] = propulsion.dcMotorCurrent(1, false, voltage, induced / p.motor_constant, motor);
        bus = power.batteryStep(p.motor_count * current, s, b, p.dt0);   % the charge is held
        voltage = bus.bus_voltage_v;
    end
    clf
    plot(step, result.theory, "-", step, result.error, "o", LineWidth=1.5)
    xlabel("Step of the simulation")
    ylabel("Error of the voltage \epsilon (V)")
    legend("Theory (12)", "Program")
    grid on
end
