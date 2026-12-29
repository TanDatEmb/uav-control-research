function varargout = open_project_file(relativePath)
%OPEN_PROJECT_FILE Open a file of the project in the editor, from any current folder (issue #369).
%   open_project_file("docs/live/math_frames.m") opens the file; the path is relative to the project folder, with forward
%   slashes. The links of docs/project_home.m, docs/live and examples call it as `matlab:open_project_file(...)`: in a
%   plain-text live script a plain relative link goes to the web browser. Without a desktop or under -batch nothing opens
%   and the result (only if asked for) is false. Error ids: uav:openProjectFile:outside, uav:openProjectFile:missing.
    arguments
        relativePath (1, 1) string
    end
    root = string(fileparts(fileparts(mfilename("fullpath"))));
    if startsWith(relativePath, ["/", "\"]) || contains(relativePath, ":") || any(split(relativePath, ["/", "\"]) == "..")
        error("uav:openProjectFile:outside", "The path must be relative to the project folder, without ..: %s", relativePath);
    end
    file = fullfile(root, relativePath);
    if ~isfile(file)
        error("uav:openProjectFile:missing", "The project has no file %s", relativePath);
    end
    opened = usejava("desktop") && ~batchStartupOptionUsed;
    if opened
        matlab.desktop.editor.openDocument(char(file));
    end
    if nargout > 0   % a link calls it without a result, so a click prints nothing and keeps ans
        varargout{1} = opened;
    end
end
