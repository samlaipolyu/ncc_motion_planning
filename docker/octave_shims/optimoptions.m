function opts = optimoptions(solver, varargin)
% Minimal stand-in for MATLAB optimoptions (replication shim): stores name/value pairs.
  opts = struct('Solver', solver);
  for n = 1:2:numel(varargin)
    opts.(varargin{n}) = varargin{n + 1};
  end
end
