function s = string(x)
% Minimal Octave stand-in for MATLAB string(): returns a cell array of char.
  if iscell(x), s = cellfun(@(e) char(string(e)), x, 'UniformOutput', false); s = s(:)';
  elseif ischar(x), s = cellstr(x)';
  elseif isnumeric(x) || islogical(x), s = arrayfun(@(v) num2str(v), x, 'UniformOutput', false);
  else s = {char(x)}; end
end
