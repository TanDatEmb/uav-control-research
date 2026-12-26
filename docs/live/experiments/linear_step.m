function x = linear_step(A, B, time)
%LINEAR_STEP States of dx/dt = A x + B for x = 0 at the first time, exact at the even steps of time (docs/live, issue #321).
    n = size(A, 1);
    step = expm([A, B; zeros(1, n + 1)] * (time(2) - time(1)));
    x = zeros(n, numel(time));
    for k = 2:numel(time)
        x(:, k) = step(1:n, 1:n) * x(:, k - 1) + step(1:n, n + 1);
    end
end
