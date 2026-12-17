function R = rotz(gamma)
% Octave replacement for MATLAB rotz (angle in degrees), replication shim.
  c = cosd(gamma); s = sind(gamma);
  R = [c -s 0; s c 0; 0 0 1];
end
