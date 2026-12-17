function varargout = plot3(varargin)
% Replication shim around Octave's plot3: MATLAB accepts a color given as a string such as
% '[0, 0.4470, 0.7410]' (used in opt.m); Octave does not, so convert it to a numeric RGB vector
% and forward to Octave's own plot3, copied by docker/demo/run_demo.m as __octave_plot3__.
  for n = 1:numel(varargin) - 1
    if ischar(varargin{n}) && strcmpi(varargin{n}, 'color') && ischar(varargin{n + 1}) ...
        && ~isempty(regexp(varargin{n + 1}, '^\s*\[', 'once'))
      varargin{n + 1} = sscanf(regexprep(varargin{n + 1}, '[\[\],;]', ' '), '%f')';
    end
  end
  [varargout{1:nargout}] = __octave_plot3__(varargin{:});
end
