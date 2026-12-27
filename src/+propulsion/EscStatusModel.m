classdef EscStatusModel < Simulink.IntEnumType
    %ESCSTATUSMODEL Telemetry of the ESCs (issue #343, ADR-0005 D31), dispatched in propulsion.escStatusStep.
    enumeration
        none (0)   % no telemetry: esc_status stays zero, no ESC online
        can (1)    % DroneCAN ESCs: a report every period, published after the delay
    end
end
