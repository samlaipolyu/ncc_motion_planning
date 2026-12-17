function [x, fval, exitflag, output] = fmincon(fun, x0, A, b, Aeq, beq, lb, ub, nonlcon, options)
% Minimal substitute for MATLAB Optimization Toolbox fmincon (replication shim), mapped onto
% Octave's built-in SQP solver sqp() (BFGS-SQP with finite-difference gradients).
% Supports bounds, linear inequalities A*x <= b and linear equalities Aeq*x = beq.
% Nonlinear constraints and options are not used by opt.m and are ignored.
  sz = size(x0); x0 = x0(:);
  if nargin < 7 || isempty(lb), lb = -Inf(size(x0)); end
  if nargin < 8 || isempty(ub), ub = Inf(size(x0)); end
  phi = @(xx) fun(reshape(xx, sz));
  if nargin >= 5 && ~isempty(Aeq)
    gfun = @(xx) Aeq * xx - beq(:);
  else
    gfun = [];
  end
  if nargin >= 3 && ~isempty(A)
    hfun = @(xx) b(:) - A * xx;
  else
    hfun = [];
  end
  % keep x0 strictly feasible w.r.t. the bounds
  x0 = min(max(x0, lb(:)), ub(:));
  [xs, obj, info, iter, nf] = sqp(x0, phi, gfun, hfun, lb(:), ub(:), 400, 1e-10);
  x = reshape(xs, sz); fval = obj;
  switch info
    case 101, exitflag = 1;
    case 104, exitflag = 2;
    case 103, exitflag = 0;
    otherwise, exitflag = -2;
  end
  output = struct('iterations', iter, 'funcCount', nf, 'sqpinfo', info);
  global NCC_FMINCON_LOG
  NCC_FMINCON_LOG(end + 1, :) = [info, iter, nf, obj];
end
