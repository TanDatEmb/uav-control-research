function eta = windWhiteNoise(seed, count)
%WINDWHITENOISE Unit normal numbers for the Dryden filters, 3 x count, one column per wind step (issue #63).
%   eta = env.windWhiteNoise(seed, count)
%     seed   integer in [0, 2^32), the seed of the scenario (cfg.seed)
%     count  integer >= 1, number of wind steps
%   The numbers come from their own stream: the same seed gives the same table bit for bit and the global random stream of
%   MATLAB does not change. A longer table starts with the shorter one. Drawn at setup, not generated code. Error id: env:input.
    if ~isa(seed, "double") || ~isreal(seed) || ~isscalar(seed) || ~(seed >= 0 && seed < 2^32) || seed ~= floor(seed) ...
            || ~isa(count, "double") || ~isreal(count) || ~isscalar(count) || ~(count >= 1 && isfinite(count)) ...
            || count ~= floor(count)
        error("env:input", "seed must be an integer in [0, 2^32) and count an integer >= 1.");
    end
    eta = randn(RandStream("mt19937ar", "Seed", seed), 3, count);
end
