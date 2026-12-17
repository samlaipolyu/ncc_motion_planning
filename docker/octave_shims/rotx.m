function R = rotx(alpha)
% Octave replacement for MATLAB rotx (angle in degrees), replication shim.
  c = cosd(alpha); s = sind(alpha);
  R = [1 0 0; 0 c -s; 0 s c];
end
