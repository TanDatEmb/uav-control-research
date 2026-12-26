function axes_of_body(q)
%AXES_OF_BODY Experiment 1 of docs/live/math_frames.m: the body axes in the world frame.
    R = frames.quatToDcm(q);
    names = ["forward" "right" "down"];
    clf
    hold on
    for n = 1:3
        quiver3(0, 0, 0, R(1, n), R(2, n), R(3, n), 0, LineWidth=2.5, DisplayName=names(n))
    end
    quiver3(zeros(1, 3), zeros(1, 3), zeros(1, 3), [1 0 0], [0 1 0], [0 0 1], 0, "k:", LineWidth=1, DisplayName="world")
    set(gca, YDir="reverse", ZDir="reverse")
    axis equal
    ahead = [R(1:2, 1); 0];
    if norm(ahead) < 1e-6
        ahead = [1; 0; 0];   % nose straight up or down
    end
    ahead = ahead / norm(ahead);   % camera behind the vehicle, to its right and above
    campos(8 * (-ahead + 0.6 * [-ahead(2); ahead(1); 0] - [0; 0; 0.6])')
    camup([0 0 -1])
    xlabel("North")
    ylabel("East")
    zlabel("Down")
    legend(Location="eastoutside")
    grid on
end
