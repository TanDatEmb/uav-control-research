function signals = signalObjects()
%SIGNALOBJECTS Unit and description of every line of the first-flight model that is not a bus (ADR-0006 D78 rule 6).
%   signals = models.signalObjects() returns a scalar struct, one Simulink.Signal per field; the field name is the line
%   name. tools/build_dictionary.m stores them, tools/build_first_flight_model.m makes the producing port resolve to its
%   object. Copies (_prev, _g0 to _g3) have no object; bus lines take their units from icd/. "" = no unit (flags, or a
%   vector of mixed units).
    rows = [ ...
        "time_plant_s", "s", "Simulation time at the plant rate"
        "time_inner_loop_s", "s", "Simulation time at the inner-loop rate"
        "x_k", "", "Plant state: position NED (m), velocity NED (m/s), quaternion wxyz FRD to NED (1), body rates FRD (rad/s)"
        "x_next", "", "Plant state after this step: position NED (m), velocity NED (m/s), quaternion wxyz FRD to NED (1), body rates FRD (rad/s)"
        "air_density_kg_m3", "kg/m^3", "Air density at the altitude of the vehicle"
        "wind_white_noise", "1", "Unit normal numbers of the wind filters: u, v, w"
        "wind_ned_m_s", "m/s", "Velocity of the air at the vehicle, NED"
        "esc_command_rad_s", "rad/s", "Speed command as the ESC receives it, after the transport delay, 16 slots"
        "omega_ref_rad_s", "rad/s", "Rotor speed reference from the ESC, 12 slots, NaN after the last rotor"
        "esc_duty", "1", "ESC duty cycle, 0 at level passThrough"
        "shaft_ref_rad_s", "rad/s", "Speed reference that drives the shaft"
        "motor_current_a", "A", "Motor current at the start of the step, 0 at level gzLag"
        "battery_current_a", "A", "Battery current of each motor, 0 at level gzLag"
        "battery_current_total_a", "A", "Battery current of all rotors, discharge positive"
        "state_of_charge", "1", "State of charge of the battery at the start of the step, not limited to 0 to 1"
        "winding_temperature_degc", "degC", "Motor winding temperature, held at levels gzLag and dcMotor"
        "rotor_speed_rad_s", "rad/s", "Rotor speed, 12 slots, NaN after the last rotor"
        "rotor_angle_rad", "rad", "Rotor angle about the thrust axis, 0 to 2 pi; held without imbalance"
        "rotor_acceleration_rad_s2", "rad/s^2", "Rotor acceleration: change of the speed in this step / time step, NaN after the last rotor"
        "propeller_thrust_n", "N", "Thrust of the propeller along the rotor axis, without ground effect"
        "rotor_thrust_n", "N", "Thrust of each rotor along its axis, with ground effect when switched on"
        "rotor_torque_nm", "N*m", "Aerodynamic torque about the rotor axis, magnitude"
        "rotor_drag_frd_n", "N", "In-plane rotor drag force on the hub, FRD"
        "rotor_rolling_frd_nm", "N*m", "Rolling moment on the hub, FRD"
        "imbalance_force_frd_n", "N", "Rotating force of the propeller imbalance on the hub, FRD"
        "propeller_level_valid", "", "Propeller level used inside its own valid range"
        "propeller_model_valid", "", "Propeller model used inside its valid range"
        "force_frd_n", "N", "Total force on the body without ground contact and weight, FRD"
        "torque_frd_nm", "N*m", "Total moment about the centre of mass without ground contact, FRD"
        "in_contact", "", "Ground contact force acts"
        "torque_sp", "1", "Normalised torque setpoint, FRD"
        "thrust_sp", "1", "Normalised thrust setpoint, FRD, -1 to 1"
        "rate_landed", "", "Rate integrator held because the vehicle is or may be landed"
        "control", "1", "Normalised motor thrust commands from the allocator"
        "torque_setpoint_achieved", "", "Allocator reached the torque setpoint"
        "unallocated_torque", "1", "Normalised torque the allocator could not reach, FRD"
        "unallocated_thrust", "1", "Normalised thrust the allocator could not reach, FRD"
        "sat_pos", "", "Torque axis saturated in the positive direction"
        "sat_neg", "", "Torque axis saturated in the negative direction"
        "rates_sp", "rad/s", "Body rate setpoint, FRD"
        "sequence_taken_off", "", "Flight sequence has seen the takeoff"
        "sequence_disarmed", "", "Flight sequence has requested the disarm"
        "speed_up_m_s", "m/s", "Upward speed limit during the takeoff ramp"
        "vel_sp", "m/s", "Velocity setpoint of the position controller, NED"];
    signals = struct();
    for k = 1:size(rows, 1)
        signal = Simulink.Signal;
        signal.Unit = char(rows(k, 2));
        signal.Description = char(rows(k, 3));
        signals.(rows(k, 1)) = signal;
    end
end
