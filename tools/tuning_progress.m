function tuning_progress(phase)
%TUNING_PROGRESS Tell the open tuning panel what its flight is doing (issue #356).
%   tuning_progress("flying"): tools/tuning_fly.m puts this call into StartFcn of the model, which runs when the model is built and the
%   simulation starts. Without a panel (a flight from the command line) it does nothing.
    fig = findall(groot, "Type", "figure", "Tag", "tuning");
    if ~isscalar(fig), return, end
    show = getappdata(fig, "progress");
    if ~isempty(show), show(phase); end
end
