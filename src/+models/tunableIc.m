function parameter = tunableIc(ic)
%TUNABLEIC The tunable parameter ic of the model from the ic of models.loopSetup.
%   parameter = models.tunableIc(ic) leaves out rotor_telemetry: only the logs read it, and the NaN of its unused rotor slots
%   would stop code generation, which allows no non-finite value in a tunable structure (#98, #183).
    parameter = models.tunable(rmfield(ic, "rotor_telemetry"));
end
