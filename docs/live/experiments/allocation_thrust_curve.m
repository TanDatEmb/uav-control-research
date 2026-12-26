function result = allocation_thrust_curve(p)
%ALLOCATION_THRUST_CURVE Experiment 3 of docs/live/math_allocation.m: thrust over the command for three factors, theory (11), (12) and program.
%   Fields: command, share (3xN, program), theory (3xN), rows: factor of the form, zero, exact factor (13).
    r = allocation_results(p);
    factors = [p.alloc.THR_MDL_FAC, 0, r.exact];
    command = linspace(0, 1, 16);
    [result.share, result.theory] = deal(zeros(3, numel(command)));
    result.command = command;
    names = ["of the form" "f = 0" "exact, (13)"];
    marks = ["o" "s" "^"];
    clf
    hold on
    for m = 1:3
        a = p.alloc;
        a.THR_MDL_FAC = factors(m);
        for n = 1:numel(command)
            [~, out] = alloc.motorOutput(command(n) * ones(4, 1), true, a);
            result.share(m, n) = usable(out.output(1));
        end
        result.theory(m, :) = theory(command, factors(m));
        fine = linspace(0, 1, 200);
        line_ = plot(fine, theory(fine, factors(m)), LineWidth=1.5, DisplayName="Factor " + names(m));
        plot(command, result.share(m, :), marks(m), Color=line_.Color, DisplayName="Program")
    end
    xlabel("Motor command u (1)")
    ylabel("Share of the usable thrust (1)")
    legend(Location="northwest")
    grid on

    function share = theory(u, f)
        if f == 0
            x = u;
        else
            x = -(1 - f) / (2 * f) + sqrt((1 - f)^2 / (4 * f^2) + u / f);
        end
        share = usable(p.alloc.SIM_GZ_EC_MIN + x * (p.alloc.SIM_GZ_EC_MAX - p.alloc.SIM_GZ_EC_MIN));
    end

    function share = usable(speed)
        share = (p.propulsion.motor_thrust_coeff_n_s2 * speed.^2 - r.low) / (r.high - r.low);
    end
end
