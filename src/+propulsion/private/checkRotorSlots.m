function checkRotorSlots(x, n)
%CHECKROTORSLOTS One value per rotor in 12 slots, the first n finite. Error id: propulsion:input.
    if ~isa(x, "double") || ~isreal(x) || ~isequal(size(x), [12 1]) || ~all(isfinite(x(1:n)))
        error("propulsion:input", "Speeds, angles, speed references, duties, integrators and torques must be real 12x1 doubles, " + ...
            "finite in the first numel(p_rotor) slots.");
    end
end
