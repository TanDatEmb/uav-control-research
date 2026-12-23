function checkDuty(esc_duty, n)
%CHECKDUTY ESC duty of n rotors in 12 slots, 0 to 1. Error id: propulsion:input.
    checkRotorSlots(esc_duty, n);
    if ~all(esc_duty(1:n) >= 0 & esc_duty(1:n) <= 1)
        error("propulsion:input", "The ESC duty must be in [0, 1].");
    end
end
