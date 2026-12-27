function propeller_universal(p)
%PROPELLER_UNIVERSAL Figure 1 of docs/live/math_propeller.m: thrust in a climb of every propeller, equation (10); p marks one propeller.
    r = propeller_results(p);
    w = linspace(0, 1.5, 200);
    clf
    hold on
    for q = [0.5 1 2]
        plot(w, climb_thrust(w, q), LineWidth=1.5, DisplayName="q_h = " + q)
    end
    plot(w, climb_thrust(w, r.q_h), "k--", LineWidth=1.5, DisplayName="this propeller")
    xlabel("Climb speed V_c/v_h (1)")
    ylabel("Thrust T/T_h (1)")
    legend(Location="southwest")
    grid on
end
