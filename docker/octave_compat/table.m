function T = table(varargin)
% Minimal Octave stand-in for MATLAB table(): stores columns + row names and
% prints them as "name | col1 | col2" when displayed.
  T = vitruvio_table_(varargin{:});
end
