function [M, scale] = mixMatrix(B)
%MIXMATRIX Normalised pseudo-inverse allocation matrix, 4x6, and the control scale, 6x1.
%   [M, scale] = alloc.mixMatrix(B) with B from alloc.effectivenessMatrix. Mirrors ControlAllocationPseudoInverse
%   (PX4 v1.18.0): M = geninv(B) (here (B'B)^-1 B', B has full column rank), then normalizeControlAllocationMatrix:
%   roll and pitch columns divided by one scale sqrt(sum(col^2) / (n / 2)), n the entries above 1e-3 (the larger of the
%   two columns' values), the yaw column by its largest entry, each thrust column by the mean absolute value of its
%   non-zero entries (an all-zero thrust column uses the z scale), then entries below 1e-3 set to 0. scale is the
%   vector PX4 keeps as _control_allocation_scale; the allocated control is scale .* (B u).
%   Error ids: alloc:params (not a 6x4 finite real double, or rank deficient).
    if ~isa(B, "double") || ~isreal(B) || ~isequal(size(B), [6 4]) || ~all(isfinite(B), "all")
        error("alloc:params", "B must be a finite real 6x4 double.");
    end
    G = B' * B;
    if rcond(G) < 1e-12
        error("alloc:params", "The effectiveness matrix is rank deficient.");
    end
    M = G \ B';
    tiny = 1e-3;
    epsf = 1.1920929e-07;   % FLT_EPSILON

    nRoll = sum(abs(M(:, 1)) > tiny);
    nPitch = sum(abs(M(:, 2)) > tiny);
    rollScale = 1;
    if nRoll > 0
        rollScale = sqrt(sum(M(:, 1) .^ 2) / (nRoll / 2));
    end
    pitchScale = 1;
    if nPitch > 0
        pitchScale = sqrt(sum(M(:, 2) .^ 2) / (nPitch / 2));
    end
    scale = ones(6, 1);
    scale(1) = max(rollScale, pitchScale);
    scale(2) = scale(1);
    scale(3) = max(M(:, 3));
    % thrust axes, z first: a column without non-zero entries takes the z scale
    for axisIdx = 2:-1:0
        col = abs(M(:, 4 + axisIdx));
        nNonZero = sum(col > epsf);
        if nNonZero > 0
            scale(4 + axisIdx) = sum(col) / nNonZero;
        else
            scale(4 + axisIdx) = scale(6);
        end
    end

    if scale(1) > epsf
        M(:, 1) = M(:, 1) / scale(1);
        M(:, 2) = M(:, 2) / scale(2);
    end
    if scale(3) > epsf
        M(:, 3) = M(:, 3) / scale(3);
    end
    if scale(4) > epsf
        M(:, 4) = M(:, 4) / scale(4);
        M(:, 5) = M(:, 5) / scale(5);
        M(:, 6) = M(:, 6) / scale(6);
    end
    M(abs(M) < tiny) = 0;
end
