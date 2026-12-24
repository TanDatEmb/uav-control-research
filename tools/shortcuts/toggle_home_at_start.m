% Project shortcut "Home at start on/off": switch whether the project opens its home page when MATLAB starts here.
if open_project_home("status")
    open_project_home("off");
    disp("The project no longer opens its home page at start. Run this shortcut again to turn it back on.");
else
    open_project_home("on");
    disp("The project opens its home page at start.");
end
