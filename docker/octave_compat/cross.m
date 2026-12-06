function c = cross(a, b, dim)
% Fast drop-in for Octave's cross() (performance only; same results). Octave's
% m-file cross() with its argument checks dominated Vitruvio's run time (~40%).
  if nargin < 3
    if numel(a) == 3 && numel(b) == 3
      c = [a(2)*b(3)-a(3)*b(2), a(3)*b(1)-a(1)*b(3), a(1)*b(2)-a(2)*b(1)];
      if iscolumn(a) && iscolumn(b), c = c.'; elseif ~isrow(a) && ~isrow(b), c = reshape(c, size(a)); end
      return
    end
    dim = find(size(a) == 3, 1);
  end
  a = shiftdim_(a, dim); b = shiftdim_(b, dim); sz = size(a);
  a = reshape(a, 3, []); b = reshape(b, 3, []);
  c = [a(2,:).*b(3,:)-a(3,:).*b(2,:); a(3,:).*b(1,:)-a(1,:).*b(3,:); a(1,:).*b(2,:)-a(2,:).*b(1,:)];
  c = ipermute(reshape(c, sz), perm_(ndims(c)*0 + max(numel(sz), dim), dim));
end
function x = shiftdim_(x, dim)
  x = permute(x, perm_(max(ndims(x), dim), dim));
end
function p = perm_(n, dim)
  p = [dim, setdiff(1:n, dim)];
end
