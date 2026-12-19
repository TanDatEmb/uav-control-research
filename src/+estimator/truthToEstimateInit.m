function s = truthToEstimateInit(p)
%TRUTHTOESTIMATEINIT Initial state of estimator.truthToEstimate: the filters start at the first sample.
%   s = estimator.truthToEstimateInit(p). p is the parameter struct of truthToEstimate (checked there). The state is
%   a fixed-field struct with no persistent variable anywhere, so a rerun with the same inputs is bit-identical.
    s = struct( ...
        "initialized", false, ...      % false until the first sample has reset both filters
        "rate_d1", zeros(3, 1), ...    % LowPassFilter2p delay element 1 (rates, FRD, rad/s)
        "rate_d2", zeros(3, 1), ...    % LowPassFilter2p delay element 2
        "accel", zeros(3, 1));         % AlphaFilter state (angular acceleration, FRD, rad/s^2)
    if nargin < 1
        error("estimator:params", "truthToEstimateInit needs the parameter struct.");
    end
end
