classdef vitruvio_table_
  properties
    RowNames = {};
    Columns = {};
    VariableNames = {};
  end
  methods
    function T = vitruvio_table_(varargin)
      k = 1;
      while k <= numel(varargin)
        if ischar(varargin{k}) && strcmp(varargin{k}, 'RowNames')
          T.RowNames = varargin{k+1}; k = k + 2;
        else
          T.Columns{end+1} = varargin{k}; T.VariableNames{end+1} = inputname(k); k = k + 1;
        end
      end
    end
    function display(T)
      hdr = sprintf('  %-50s', '');
      for c = 1:numel(T.Columns), hdr = [hdr sprintf(' | %s', T.VariableNames{c})]; end
      disp(hdr);
      for r = 1:numel(T.RowNames)
        line = sprintf('  %-50s', T.RowNames{r});
        for c = 1:numel(T.Columns)
          v = T.Columns{c}; e = '';
          if r <= numel(v)
            e = v{r};
            if iscell(e), e = strjoin(cellfun(@num2str, e, 'UniformOutput', false), ' ');
            elseif ~ischar(e), e = num2str(e); end
          end
          line = [line sprintf(' | %s', e)];
        end
        disp(line);
      end
      disp('');
    end
  end
end
