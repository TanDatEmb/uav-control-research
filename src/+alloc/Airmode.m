classdef Airmode < Simulink.IntEnumType
    %AIRMODE Which axes may raise the total thrust to keep their torque; the values are those of PX4 MC_AIRMODE.
    enumeration
        disabled (0)       % thrust is only reduced; roll and pitch are cut near zero thrust
        rollPitch (1)      % thrust may rise for roll and pitch, yaw is added after them
        rollPitchYaw (2)   % thrust may rise for all three
    end
end
