%[text] # Reference: levels, rates and values of the model
%[text] The tables on this page are read from the project when it runs.
[p, k] = home_setup();
%%
%[text] ## Levels of detail
%[text] Several parts of the model have more than one level. Each column is a named set, and the first one is the default. The chapters explain what each level means.
home_levels()
%%
%[text] ## The model at a glance
%[text] The model runs in four rate groups, g0 to g3. The table is read from `models.loopSetup`, so it follows the code.
table(categorical(["g0"; "g1"; "g2"; "g3"]), [p.dt0; p.dt1; p.dt2; p.dt3], 1 ./ [p.dt0; p.dt1; p.dt2; p.dt3], VariableNames=["Group" "Step_s" "Rate_Hz"])
%%
%[text] ## The schedule
%[text] One row per block, in the order it executes at a shared hit. `Page` is where the block sits in the model, `Rate` the rate of its group, `Calls` the function the row runs.
home_schedule(p)
%%
%[text] ## Which value a block reads
%[text] A loop needs a value from the step before somewhere, or it would wait for itself. In the model these places are the blocks with `delay` in their name. The most important ones:
%[text] - The motors read the command of the controller step before.
%[text] - The rotors read the state of the body at the start of the step, and the body then moves with the forces they give.
%[text] - The motor reads the propeller torque, and the battery the current, of the step before.
%[text] - The rate controller reads the saturation flags of the step before. \
%%
%[text] ## Variables
%[text] Every value that `models.loopSetup` hands to the model, all of it and not a selection: `p` holds the values that stay the same during a run, `k` the values that may change under Fast Restart, each name is its path. A new field of `config/` shows up here without a change of this page.
home_variables(p, "p")
home_variables(k, "k")

%[appendix]{"version":"1.0"}
%---
%[metadata:view]
%   data: {"layout":"inline"}
%---
