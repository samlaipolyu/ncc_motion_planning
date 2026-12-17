function R = roty(beta)
% Octave replacement for MATLAB roty (angle in degrees), replication shim.
  c = cosd(beta); s = sind(beta);
  R = [c 0 s; 0 1 0; -s 0 c];
end
