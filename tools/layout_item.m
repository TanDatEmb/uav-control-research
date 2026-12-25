function item = layout_item(kind, varargin)
%LAYOUT_ITEM Constructor of the data layout_extract returns and layout_lint reads (issue #242, ADR-0008 D1).
%   b = layout_item("block", name, type, [l t r b], Name=Value, ...)   a block; pixels of the canvas
%   n = layout_item("line", points, src, srcPort, dst, dstPort, Name=Value)   one polyline from an output to an input
%   a = layout_item("area", label, [l t r b], Name=Value)   an area annotation
%   p = layout_item("page", path, blocks, lines, areas, class)   one page; class is "flow" (default), "variant" or "dashboard"
%   Block options: ins, outs (Nx2 port positions, in port order), fill, border (1x3 RGB in 0..1, [] when unset),
%   showName, nameBelow, tag (Goto or From tag), tagVis, icon (file of image(...)), iconBox (normalised [x y w h]),
%   footer (text of the block icon below the picture), inLabels, outLabels (port names), code (text the block
%   reads: Constant value, MATLAB Function script), value (Constant value text).
%   portName: Element of a bus element port, else its PortName (the signal it shows; its block name differs).
%   Line options: name (signal name), fromPort (the polyline starts on the port itself, no branch point first).
%   Area options: fill.
    switch kind
        case "block"
            p = inputParser;
            p.addRequired("name"); p.addRequired("type"); p.addRequired("box");
            p.addParameter("ins", zeros(0, 2)); p.addParameter("outs", zeros(0, 2));
            p.addParameter("fill", zeros(0, 3)); p.addParameter("border", zeros(0, 3));
            p.addParameter("showName", true); p.addParameter("nameBelow", true);
            p.addParameter("tag", ""); p.addParameter("tagVis", "");
            p.addParameter("icon", ""); p.addParameter("iconBox", zeros(0, 4)); p.addParameter("footer", "");
            p.addParameter("inLabels", strings(0, 1)); p.addParameter("outLabels", strings(0, 1));
            p.addParameter("code", ""); p.addParameter("value", ""); p.addParameter("portName", "");
            p.parse(varargin{:});
            r = p.Results;
            box = r.box(:)';
            item = struct("name", string(r.name), "type", string(r.type), "l", box(1), "t", box(2), "r", box(3), ...
                "b", box(4), "ins", reshape(r.ins, [], 2), "outs", reshape(r.outs, [], 2), ...
                "fill", reshape(r.fill, [], 3), "border", reshape(r.border, [], 3), "showName", logical(r.showName), ...
                "nameBelow", logical(r.nameBelow), "tag", string(r.tag), "tagVis", string(r.tagVis), ...
                "icon", string(r.icon), "iconBox", reshape(r.iconBox, [], 4), "footer", string(r.footer), ...
                "inLabels", string(r.inLabels(:)), "outLabels", string(r.outLabels(:)), ...
                "code", string(r.code), "value", string(r.value), "portName", string(r.portName));
        case "line"
            p = inputParser;
            p.addRequired("points"); p.addRequired("src"); p.addRequired("srcPort");
            p.addRequired("dst"); p.addRequired("dstPort");
            p.addParameter("name", ""); p.addParameter("fromPort", true);
            p.parse(varargin{:});
            r = p.Results;
            item = struct("pts", reshape(r.points, [], 2), "src", string(r.src), "sp", r.srcPort, ...
                "dst", string(r.dst), "dp", r.dstPort, "name", string(r.name), "fromPort", logical(r.fromPort));
        case "area"
            p = inputParser;
            p.addRequired("label"); p.addRequired("box"); p.addParameter("fill", zeros(0, 3));
            p.parse(varargin{:});
            r = p.Results;
            box = r.box(:)';
            item = struct("label", string(r.label), "l", box(1), "t", box(2), "r", box(3), "b", box(4), ...
                "fill", reshape(r.fill, [], 3));
        case "page"
            cls = "flow";
            if numel(varargin) > 4, cls = string(varargin{5}); end
            path = string(varargin{1});
            item = struct("path", path, "top", ~contains(path, "/"), "blocks", varargin{2}, "lines", varargin{3}, ...
                "areas", varargin{4}, "cls", cls);
        otherwise
            error("layout_item:kind", "unknown kind %s", kind);
    end
end
