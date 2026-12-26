function run = one_rotor(p, dcMotor, command, speed, state)
%ONE_ROTOR One rotor of the model in still air, for the experiments of docs/live (issue #321).
%   run = one_rotor(p, dcMotor, command, speed [, state]) steps propulsion.rotorStep with p.dt0 through the speed commands (rad/s), from the
%   given speed or state. dcMotor true: motor level dcMotor with the ESC governor, false: gzLag. All other parts at the level of p.
%   Fields: speed (rad/s, at the start of each step), duty, current (A), both during the step, and the last state.
    parameters = p.propulsion;
    if dcMotor
        parameters.level.motor = propulsion.MotorModel.dcMotor;
        parameters.level.esc = propulsion.EscModel.governor;
    else
        parameters.level.motor = propulsion.MotorModel.gzLag;
        parameters.level.esc = propulsion.EscModel.passThrough;
    end
    if nargin < 5
        state = propulsion.rotorStepInit(speed);
    end
    air = plant.rotorEnvironment([zeros(6, 1); 1; zeros(6, 1)], zeros(3, 1), p.environment.air_density_kg_m3, 0);
    bus = struct("bus_voltage_v", p.battery_params.bus_voltage_v);
    [run.speed, run.duty, run.current] = deal(zeros(size(command)));
    for n = 1:numel(command)
        run.speed(n) = state.omega_rad_s;
        [y, state] = propulsion.rotorStep(command(n), state, air, bus, p.rotor(1), parameters, p.dt0);
        run.duty(n) = y.esc_duty;
        run.current(n) = y.motor_current_a;
    end
    run.state = state;
end
