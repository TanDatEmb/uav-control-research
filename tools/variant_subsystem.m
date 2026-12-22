function variant_subsystem(path, inputs, outputs, choices)
%VARIANT_SUBSYSTEM Add a Variant Subsystem whose choices have equal ports (issue #152, ADR-0006 D77 rules 2, 4 and 6).
%   variant_subsystem(path, inputs, outputs, choices)
%     path             full block path, the parent system is open
%     inputs, outputs  port names in port order, the same at the boundary and in every choice
%     choices          Mx2 string: subsystem name, name of its Simulink.VariantExpression (tools/variant_selector.m)
%   The choices are empty but for their ports; the caller adds the blocks and lines inside.
    arguments
        path (1, 1) string
        inputs (1, :) string {mustBeValidVariableName}
        outputs (1, :) string {mustBeValidVariableName}
        choices (:, 2) string {mustBeNonempty, mustBeValidVariableName}   % rejects (default) and an inline condition
    end
    add_block("simulink/Ports & Subsystems/Variant Subsystem", path);
    Simulink.SubSystem.deleteContents(path);
    addPorts(path, inputs, outputs);
    for k = 1:size(choices, 1)
        choice = path + "/" + choices(k, 1);
        add_block("built-in/Subsystem", choice, "Position", [200, 100 * k, 400, 100 * k + 60]);
        addPorts(choice, inputs, outputs);
        set_param(choice, "VariantControl", choices(k, 2), "TreatAsAtomicUnit", "on");   % startup rejects a virtual choice
    end
    set_param(path, "VariantControlMode", "expression", "VariantActivationTime", "startup", "AllowZeroVariantControls", "off");
end

function addPorts(path, inputs, outputs)
    for k = 1:numel(inputs)
        add_block("built-in/Inport", path + "/" + inputs(k), "Position", [20, 40 * k, 50, 40 * k + 14]);
    end
    for k = 1:numel(outputs)
        add_block("built-in/Outport", path + "/" + outputs(k), "Position", [600, 40 * k, 630, 40 * k + 14]);
    end
end
