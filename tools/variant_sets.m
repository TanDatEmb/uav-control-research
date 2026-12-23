function sets = variant_sets()
%VARIANT_SETS Named variant choices of the model: one enum member per swappable part (issue #152, ADR-0006 D77).
%   sets.<set>.<part> is the value of the selector variant_<part> (tools/variant_selector.m). x500_L0 is the default and
%   equals the levels in config/. A part is added together with its Variant Subsystem; the values of each level stay in
%   config/.
    sets.x500_L0 = struct("propeller", propulsion.PropellerModel.gzHover, "atmosphere", env.AtmosphereModel.isaSeaLevel);
    sets.x500_L1 = struct("propeller", propulsion.PropellerModel.gzFull, "atmosphere", env.AtmosphereModel.isaAltitude);
    sets.x500_L2 = struct("propeller", propulsion.PropellerModel.bemt, "atmosphere", env.AtmosphereModel.isaAltitude);
end
