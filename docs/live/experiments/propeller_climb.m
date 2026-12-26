function result = propeller_climb(p)
%PROPELLER_CLIMB Experiment 2 of docs/live/math_propeller.m: thrust at the hover speed, climbing up to 1.4 times the
%   induced velocity in hover.
%   Fields: climb (m/s), thrust (model, level bemt), theory (equations (4) and (5)), both in N.
    speed = hover_speed(p);
    climb = linspace(0, 1.4, 9) * p.propulsion.blade.hover_inflow_ratio * speed * p.propulsion.blade.radius_m;
    result = struct("climb", climb, "thrust", zeros(size(climb)), "theory", climbTheory(p.propulsion.blade, speed, climb));
    for n = 1:numel(climb)
        result.thrust(n) = rotor_in_climb(p, propulsion.PropellerModel.bemt, speed, climb(n));
    end
    fine = linspace(min(climb), max(climb), 100);
    clf
    plot(fine, climbTheory(p.propulsion.blade, speed, fine), "-", climb, result.thrust, "o", LineWidth=1.5)
    yline(p.propulsion.motor_thrust_coeff_n_s2 * speed^2, "--", LineWidth=1.2)
    xlabel("Climb speed V_c (m/s)")
    ylabel("Thrust T (N)")
    legend("Equations (4) and (5)", "Model, bemt (L2)", "Square law", Location="southwest")
    grid on
end

function thrust = climbTheory(blade, speed, climb)
    tip = speed * blade.radius_m;
    slope = blade.solidity * blade.lift_slope_per_rad;
    b = slope / 8 - climb / tip;
    inflow = -b / 2 + sqrt(b.^2 / 4 + slope * blade.pitch_75_rad / 12);
    coefficient = slope / 2 * (blade.pitch_75_rad / 3 - inflow / 2);
    thrust = blade.reference_density_kg_m3 * pi * blade.radius_m^2 * tip^2 * coefficient;
end
