function T = load_kl(name)
%LOAD_KL  A KinetusLab result (../data/<name>.csv) as a table.
T = readtable(fullfile(fileparts(mfilename('fullpath')), '..', 'data', [name '.csv']));
end
