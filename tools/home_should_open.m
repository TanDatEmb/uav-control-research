function open = home_should_open(action, desktop, batch, switchOn)
%HOME_SHOULD_OPEN Decide whether tools/open_project_home.m opens the page and the model (issue #250).
%   open = home_should_open(action, desktop, batch, switchOn) with action "open", "startup" or "model", desktop = usejava("desktop"),
%   batch = batchStartupOptionUsed and switchOn the user's preference. Nothing opens without a desktop or under -batch; a start
%   (action "startup") also needs the switch on. A pure function, so tests/projectHomeTest.m can try every case.
    open = desktop && ~batch && (action ~= "startup" || switchOn);
end
