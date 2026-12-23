function [e, pct] = max_error(kl, ref)
%MAX_ERROR  Largest absolute difference, and as a percentage of the largest |reference|.
assert(isequal(size(kl), size(ref)))
e = max(abs(kl - ref));
pct = 100 * e / max(abs(ref));
end
