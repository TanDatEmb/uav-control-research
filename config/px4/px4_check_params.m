function px4_check_params(params)
%PX4_CHECK_PARAMS Reject PX4 parameters the first flight does not support (not a dictionary entry).
%   px4_check_params(params) takes a scalar struct whose UPPER_CASE fields are PX4 parameters and raises
%   px4param:unsupported for a fixed parameter with another value than the manifest holds, and for a parameter of
%   class later or out (not read yet, or never read). impl parameters pass. An UPPER_CASE field that matches no
%   manifest row raises px4param:unknown. A misspelt name under a catch-all row (CA_*, COM_*, SIM_GZ_*) is
%   reported as class out or later, not unknown. Other fields (snake_case, SI suffix) are not PX4 parameters and are ignored.
%   tools/build_dictionary calls it on the PX4 fields of the config it builds (issue #56).
    manifest = px4_param_manifest();
    for name = reshape(string(fieldnames(params)), 1, [])
        if isempty(regexp(name, "^[A-Z][A-Z0-9_]*$", "once"))
            continue
        end
        row = find(arrayfun(@(p) ~isempty(regexp(name, "^" + regexprep(regexptranslate("escape", p), ["\\\*", "\\\?"], [".*", "."]) + "$", "once")), manifest.name), 1);
        if isempty(row)
            error("px4param:unknown", "%s is not in the PX4 parameter manifest.", name);
        end
        switch manifest.class(row)
            case "fixed"
                if ~isequal(params.(name), manifest.value_used(row))
                    error("px4param:unsupported", "%s is fixed at %g in the first flight; %g is not supported.", ...
                        name, manifest.value_used(row), params.(name));
                end
            case {"later", "out"}
                error("px4param:unsupported", "%s is class %s (%s): not read in the first flight.", ...
                    name, manifest.class(row), manifest.reason(row));
        end
    end
end
