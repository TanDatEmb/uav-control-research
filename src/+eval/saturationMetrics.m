function m = saturationMetrics(command, flying, hold)
%SATURATIONMETRICS Share of saturated samples in flight and motor command range in the holds (issue #57).
%   m = eval.saturationMetrics(command, flying, hold) takes the normalised motor commands (NxM, 0 and 1 at the ends of the
%   motor speed range) and two Nx1 logical masks. Fields:
%     saturated_pct   samples with any motor at 0 or 1 (within 1e-9), percent of the flying samples
%     hold_min, hold_max   smallest and largest command of any motor over the hold samples
%   Error id: eval:input (sizes, non-finite commands, an empty mask).
    n = size(command, 1);
    if ~ismatrix(command) || isempty(command) || ~islogical(flying) || ~islogical(hold) || ~isequal(size(flying), [n 1]) || ~isequal(size(hold), [n 1]) ...
            || ~any(flying) || ~any(hold) || ~all(isfinite(command), "all")
        error("eval:input", "command must be finite NxM, flying and hold Nx1 logical with at least one true sample.");
    end
    saturated = any(command <= 1e-9 | command >= 1 - 1e-9, 2);
    m.saturated_pct = 100 * nnz(saturated & flying) / nnz(flying);
    m.hold_min = min(command(hold, :), [], "all");
    m.hold_max = max(command(hold, :), [], "all");
end
