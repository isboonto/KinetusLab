function v = kl_value(name)
%KL_VALUE  One number from ../data/summary.csv.
persistent S
if isempty(S), S = load_kl('summary'); end
v = S.value(strcmp(S.quantity, name));
assert(isscalar(v), 'no value %s', name)
end
