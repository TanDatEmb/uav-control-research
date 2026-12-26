function result = motor_measured(p)
%MOTOR_MEASURED Experiment 5 of docs/live/math_motor.m: the equations against the bench test of a real motor.
%   Measured: T-Motor AIR2216II KV920 with propeller T1045 at 16 V, table and data sheet of https://store.tmotor.com/goods.php?id=1220
%   (read 2026-12-26). The theory uses the motor data of that sheet; the torque coefficient is fitted to the measured torque, so the
%   comparison tests the motor equations and not a propeller. Fields: speed (rad/s), current, current_theory (battery, A), top_theory (rad/s).
    measured = [ ...   % torque N m, battery current A, rpm; throttle from 30 to 100 percent in steps of 5
        0.03 1.44 4042; 0.04 1.87 4469; 0.05 2.29 4855; 0.05 2.86 5301; 0.06 3.60 5780; 0.08 4.53 6298; 0.09 5.61 6800; ...
        0.10 6.78 7281; 0.11 7.92 7679; 0.12 9.20 8096; 0.14 10.59 8468; 0.15 12.11 8867; 0.16 13.81 9257; 0.18 15.68 9675; ...
        0.18 16.37 9857];
    speed = measured(:, 3) * 2 * pi / 60;
    torqueCoefficient = (speed.^2) \ measured(:, 1);
    q = motor_variant(p, speedConstant=920, resistance=0.115, noLoadCurrent=0.8, voltage=16, ...
        torquePerThrust=torqueCoefficient / p.propulsion.motor_thrust_coeff_n_s2);
    result = struct("speed", speed, "current", measured(:, 2), "current_theory", batteryCurrent(q, speed), "top_theory", motor_top_speed(q));

    clf
    fine = linspace(speed(1), result.top_theory, 200);
    plot(fine, batteryCurrent(q, fine), "-", speed, result.current, "s", LineWidth=1.5)
    hold on
    plot(speed(end), result.current(end), "kx", result.top_theory, batteryCurrent(q, result.top_theory), "k*", MarkerSize=11, LineWidth=1.5)
    xlabel("Rotor speed \omega (rad/s)")
    ylabel("Battery current (A)")
    legend("Theory", "Measured", "Full throttle, measured", "Full duty, theory", Location="northwest")
    grid on
end

function current = batteryCurrent(p, speed)
    m = p.propulsion.motor;
    motorCurrent = p.propulsion.rotor_moment_coeff_nm_s2 * speed.^2 / m.torque_constant_nm_a + m.no_load_current_a;
    duty = (m.torque_constant_nm_a * speed + m.winding_resistance_ohm * motorCurrent) / p.battery_params.bus_voltage_v;
    current = duty .* motorCurrent;
end
