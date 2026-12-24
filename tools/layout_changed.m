function keys = layout_changed(current, base)
%LAYOUT_CHANGED Blocks that are new or different in NOW compared with BASE, as "page|name" keys (ADR-0008 D4a).
%   CURRENT and BASE are page structs from layout_extract. A block is changed when its type, box, fill, tag, icon or
%   footer differs, or when it did not exist. A new page makes all its blocks new.
    sig = @(b) string(jsonencode({b.type, round([b.l b.t b.r b.b], 2), b.fill, b.tag, b.icon, b.footer}));
    old = dictionary(string.empty, string.empty);
    for p = base
        for b = p.blocks
            old(p.path + "|" + b.name) = sig(b);
        end
    end
    keys = strings(0, 1);
    for p = current
        for b = p.blocks
            k = p.path + "|" + b.name;
            if ~isKey(old, k) || old(k) ~= sig(b)
                keys(end + 1, 1) = k; %#ok<AGROW>
            end
        end
    end
end
