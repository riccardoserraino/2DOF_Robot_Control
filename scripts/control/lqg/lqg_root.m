function root = lqg_root()
%LQG_ROOT  Root of the repository: the first folder above this file that contains data/ and scripts/.
root = fileparts(mfilename('fullpath'));
while ~(isfolder(fullfile(root, 'data')) && isfolder(fullfile(root, 'scripts')))
    parent = fileparts(root);
    if strcmp(parent, root), error('Repository root (data/ + scripts/) not found above %s', mfilename('fullpath')); end
    root = parent;
end
end
