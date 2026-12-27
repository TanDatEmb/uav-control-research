function [esc_status, s] = escStatusStep(rotor_telemetry, power, time_s, s, p_rotor, p_esc_status, dt)
%ESCSTATUSSTEP Telemetry of the ESCs as the PX4 topic esc_status, as from DroneCAN ESCs (issue #343, ADR-0004).
%   [esc_status, s] = propulsion.escStatusStep(rotor_telemetry, power, time_s, s, p_rotor, p_esc_status, dt)
%     rotor_telemetry  RotorTelemetry bus, slots 1..N read, N = numel(p_rotor) <= 12; esc_current is battery_current_a
%     power            PowerBus bus, the voltage at the ESCs
%     time_s           s, time of this step, >= 0
%     s                state of propulsion.escStatusStepInit, which checks p_esc_status
%     p_esc_status     config/vehicle/esc_status_params.m;  dt  s, > 0, the one given to escStatusStepInit
%     esc_status       EscStatus bus, held between two publications
%   Level can: a sample at every multiple of esc_status_period_s, published esc_status_delay_s later with the time of the
%   publication, because PX4 stamps a report when it arrives. Level none: esc_status stays zero.
%   Fields without a model: esc_temperature NaN (DroneCAN esc.Status: unknown is NaN), failures 0. motor_temperature is the
%   winding temperature, constant until it is modelled. With motor gzLag the current is 0, as in RotorTelemetry.
%   As in the PX4 v1.18.0 DroneCAN driver esc_armed_flags has every ESC, also when disarmed. Unlike there the ESCs report
%   together, so counter counts publications. The number formats on the CAN bus (float16, int18)
%   and the separate esc.StatusExtended message with the motor temperature are not modelled.
%   Error id: propulsion:input.
    if p_esc_status.level.esc_status == propulsion.EscStatusModel.can   % if, not switch: faster on an enum at 4 kHz
        n = numel(p_rotor);
        if n < 1 || n > 12 || ~isa(time_s, "double") || ~isscalar(time_s) || ~isreal(time_s) || ~isfinite(time_s) || time_s < 0
            error("propulsion:input", "1 to 12 rotors and a finite time_s >= 0 are needed.");
        end
        wait = round(p_esc_status.esc_status_delay_s / dt);
        phase = mod(round(time_s / dt), round(p_esc_status.esc_status_period_s / dt));
        if s.in_transit && phase == mod(wait, round(p_esc_status.esc_status_period_s / dt))
            s = publish(s, time_s, n);   % before a new sample, for a delay of one period
        end
        if phase == 0
            checkRotorSlots(rotor_telemetry.rotor_speed_rad_s, n);
            checkRotorSlots(rotor_telemetry.battery_current_a, n);
            checkRotorSlots(rotor_telemetry.winding_temperature_degc, n);   % int16 would turn a NaN into 0 degC
            if ~isa(power.bus_voltage_v, "double") || ~isscalar(power.bus_voltage_v) || ~isreal(power.bus_voltage_v) ...
                    || ~isfinite(power.bus_voltage_v)
                error("propulsion:input", "The bus voltage must be a finite real double scalar.");
            end
            for i = 1:n
                s.sampled(i).esc_rpm = int32(round(frames.radPerSecToRpm(rotor_telemetry.rotor_speed_rad_s(i))));
                s.sampled(i).esc_voltage = power.bus_voltage_v;
                s.sampled(i).esc_current = rotor_telemetry.battery_current_a(i);
                s.sampled(i).esc_temperature = NaN;
                s.sampled(i).motor_temperature = int16(round(rotor_telemetry.winding_temperature_degc(i)));
            end
            s.in_transit = true;
            if wait == 0
                s = publish(s, time_s, n);
            end
        end
    end
    esc_status = s.esc_status;
end

function s = publish(s, time_s, n)
    s.esc_status.timestamp = util.timeSToUs(time_s);
    if s.esc_status.counter == intmax("uint16")   % MATLAB saturates, PX4 wraps
        s.esc_status.counter = uint16(0);
    else
        s.esc_status.counter = s.esc_status.counter + uint16(1);
    end
    s.esc_status.esc_count = uint8(n);
    s.esc_status.esc_connectiontype = uint8(4);   % ESC_CONNECTION_TYPE_CAN
    if s.esc_status.timestamp > 0   % PX4 takes a report with the time 0 (only with delay 0) as none
        s.esc_status.esc_online_flags = uint16(2^n - 1);
    end
    s.esc_status.esc_armed_flags = uint16(2^n - 1);
    for i = 1:n
        s.esc_status.esc(i) = s.sampled(i);
        s.esc_status.esc(i).timestamp = s.esc_status.timestamp;
    end
    s.in_transit = false;
end
