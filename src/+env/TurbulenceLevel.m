classdef TurbulenceLevel < Simulink.IntEnumType
    %TURBULENCELEVEL Turbulence levels of MIL-F-8785C, figure 9, for env.windPreset (#336); values in config/env/wind_presets.m.
    enumeration
        none (0)
        light (1)      % W_20 = 15 kt
        moderate (2)   % W_20 = 30 kt
        severe (3)     % W_20 = 45 kt
    end
end
