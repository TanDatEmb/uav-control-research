function varargout = layout_roles(what, varargin)
%LAYOUT_ROLES Fills of ADR-0008 (K1, K2, TC): which colour a block, an area or a tag has to carry.
%   [fill, role] = layout_roles("block", pagePath, blockName)   fill of a block by the role of its path (K1)
%   fill = layout_roles("rate", ms)                              fill of an area by its rate group (K2)
%   fill = layout_roles("tag", class)                            fill of a tag by the class of its signal (TC)
%   rgb = layout_roles("hex", "#DDEBF7")                         0..1 triple of a hex colour
%   Fills are RGB triples in 0..1. The sets of electrical, air and mechanical blocks come from the drawing scripts
%   of the approved pages (ADR-0008 K1); a block outside every set is flight software above flight_stack and
%   rigid-body physics inside vehicle.
    switch what
        case "hex"
            varargout{1} = hex2rgb(string(varargin{1}));
        case "block"
            [fill, role] = blockFill(string(varargin{1}), string(varargin{2}));
            varargout = {fill, role};
        case "rate"
            ms = varargin{1};
            switch ms
                case 2, varargout{1} = hex2rgb("#CCE2F7");
                case 4, varargout{1} = hex2rgb("#DBEAFA");
                case 20, varargout{1} = hex2rgb("#E8F2FC");
                otherwise, varargout{1} = zeros(0, 3);
            end
        case "tag"
            switch string(varargin{1})
                case "setpoint", varargout{1} = hex2rgb("#BDD7EE");
                case "estimate", varargout{1} = hex2rgb("#C6E0B4");
                case "status", varargout{1} = hex2rgb("#FFE699");
                case "physics", varargout{1} = hex2rgb("#EAD1DC");
                case "parameter", varargout{1} = hex2rgb("#D9D9D9");
                case "truth", varargout{1} = [1 1 1];
                otherwise, varargout{1} = zeros(0, 3);
            end
        otherwise
            error("layout_roles:what", "unknown request %s", what);
    end
end

function [fill, role] = blockFill(page, name)
    elec = ["battery", "battery_current_sum", "command_link", "esc", "motor_electrical", "idealSource", "rint", "thevenin", ...
        "governor", "passThrough", "esc_step", "battery_step", "esc_status"];
    mech = ["rigid_body", "motor_mechanical", "wrench_sum", "hub_wrench", "imbalance", "momentum", "reactionOnly", ...
        "x_delay"];
    air = ["air_density", "body_aero", "propeller_aero", "ground_effect", "vortex_ring", "rotor_environment_step", ...
        "wind", "dryden", "steady", "isaAltitude", "isaSeaLevel", "none", "quadraticDrag", "advanceRatioTable", ...
        "bemt", "gzFull", "gzHover"];
    path = page + "/" + name;
    parts = split(path, "/");
    if contains(path, "/flight_stack")
        role = "flight";
    elseif contains(path, "/scenario") || any(name == ["scenario", "clock_and_wind_noise", "push_events", "mass_properties_l0"])
        role = "experiment";
    elseif contains(path, "/monitor") || any(name == ["monitor", "flight_analysis", "settings", "chart_readout", "flight_readout"])
        role = "tools";
    elseif any(ismember(parts, elec))
        role = "electrical";
    elseif any(ismember(parts, air))
        role = "air";
    elseif any(ismember(parts, mech)) || any(name == ["truth_publisher", "wind_and_truth", "physics", "vehicle"])
        role = "mechanical";
    elseif contains(path, "/vehicle")
        role = "mechanical";
    else
        role = "flight";
    end
    hex = struct("flight", "#DDEBF7", "experiment", "#E2F0D9", "tools", "#EDEDED", "electrical", "#FFF2CC", ...
        "air", "#F2EBDD", "mechanical", "#FBE5D6");
    fill = hex2rgb(hex.(role));
end

function rgb = hex2rgb(h)
    h = char(extractAfter(h, "#"));
    rgb = [hex2dec(h(1:2)), hex2dec(h(3:4)), hex2dec(h(5:6))] / 255;
end
