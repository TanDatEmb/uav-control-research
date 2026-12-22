function names = variant_selector(section, part, default)
%VARIANT_SELECTOR Dictionary entries that select the choice of one swappable part (issue #152, ADR-0006 D77 rules 1 to 3).
%   names = variant_selector(section, part, default) adds to the dictionary section
%     variant_<part>           Simulink.Parameter that holds the enum member default (storage class Auto)
%     variant_<part>_<member>  Simulink.VariantExpression, one per member of the class of default
%   and returns the expression names in the order of the members. A condition compares with the integer value of the member:
%   at activation time startup, R2025b rejects the name of an enum class inside a package.
    arguments
        section (1, 1)
        part (1, 1) string {mustBeValidVariableName}
        default (1, 1) {mustBeA(default, "Simulink.IntEnumType")}
    end
    selector = "variant_" + part;
    addEntry(section, char(selector), Simulink.Parameter(default));
    members = reshape(enumeration(default), 1, []);
    names = selector + "_" + string(members);
    for k = 1:numel(members)
        addEntry(section, char(names(k)), Simulink.VariantExpression(char(selector + " == " + int32(members(k)))));
    end
end
