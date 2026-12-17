function eul = rotm2eul(R, seq)
% Octave replacement for Robotics System Toolbox rotm2eul (replication shim).
% Supports the sequences 'ZYX' (default) and 'ZYZ' with the same conventions and
% singularity handling as MATLAB (Shoemake's generic Euler-angle extraction).
  if nargin < 2, seq = 'ZYX'; end
  switch upper(seq)
    case 'ZYX', firstAxis = 1; repetition = 0; parity = 0;
    case 'ZYZ', firstAxis = 3; repetition = 1; parity = 1;
    otherwise, error('rotm2eul: sequence %s not supported by this shim', seq);
  end
  nextAxis = [2 3 1 2];
  i = firstAxis; j = nextAxis(i + parity); k = nextAxis(i - parity + 1);
  N = size(R, 3); eul = zeros(N, 3);
  for n = 1:N
    r = R(:, :, n);
    if repetition
      sy = sqrt(r(i, j)^2 + r(i, k)^2);
      if sy < 10 * eps
        e = [atan2(-r(j, k), r(j, j)), atan2(sy, r(i, i)), 0];
      else
        e = [atan2(r(i, j), r(i, k)), atan2(sy, r(i, i)), atan2(r(j, i), -r(k, i))];
      end
    else
      sy = sqrt(r(i, i)^2 + r(j, i)^2);
      if sy < 10 * eps
        e = [atan2(-r(j, k), r(j, j)), atan2(-r(k, i), sy), 0];
      else
        e = [atan2(r(k, j), r(k, k)), atan2(-r(k, i), sy), atan2(r(j, i), r(i, i))];
      end
    end
    if parity, e = -e; end
    eul(n, :) = e([3 2 1]);
  end
end
