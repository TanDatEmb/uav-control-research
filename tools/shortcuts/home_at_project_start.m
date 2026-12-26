% Startup file of the project (tools/create_shortcuts.m): the project home page opens with the project, however the project is
% opened. Nothing opens without a desktop, under -batch or with the switch off. A failure must not stop the project start.
try
    open_project_home("startup");
catch err
    warning("startup:home", "The project home did not open: %s", err.message);
end
