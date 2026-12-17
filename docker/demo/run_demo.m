% Headless demo driver for ncc_motion_planning (replication).
% Runs the upstream opt.m unchanged under Octave (toolbox shims in docker/octave_shims),
% then checks the tip-tracking and tip-orientation errors of the planned motion.
1;
ncc_root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
addpath(fullfile(ncc_root, 'docker', 'octave_shims'));
addpath(ncc_root);
% Octave's own plot3, renamed, so that the plot3 shim (string colour specs) can forward to it.
ncc_gen = tempname(); mkdir(ncc_gen);
ncc_src = fileread(fullfile(OCTAVE_HOME, 'share', 'octave', OCTAVE_VERSION, 'm', 'plot', 'draw', 'plot3.m'));
ncc_src = regexprep(ncc_src, 'function h = plot3 \(', 'function h = __octave_plot3__ (', 'once');
ncc_fid = fopen(fullfile(ncc_gen, '__octave_plot3__.m'), 'w'); fputs(ncc_fid, ncc_src); fclose(ncc_fid);
addpath(ncc_gen);
warning('off', 'Octave:gnuplot-graphics');
warning('off', 'Octave:shadowed-function');
graphics_toolkit('gnuplot');
set(0, 'defaultfigurevisible', 'off');
global NCC_FMINCON_LOG NCC_T0
NCC_FMINCON_LOG = zeros(0, 4);
cd(ncc_root);

printf('[demo] running opt.m (figure-8 trajectory, constant tip orientation) ...\n');
NCC_T0 = tic;
opt;                              % upstream script (starts with `clear`, globals survive)
global NCC_FMINCON_LOG NCC_T0
ncc_elapsed = toc(NCC_T0);        % `tic` is restarted by opt.m, use our own handle
ncc_root = fileparts(fileparts(fileparts(mfilename('fullpath'))));

out_dir = getenv('DEMO_OUT');
if isempty(out_dir)
  out_dir = tempname();
  if exist('/out', 'dir') && system('test -w /out') == 0, out_dir = '/out'; end
end
if ~exist(out_dir, 'dir'), mkdir(out_dir); end
pos_tol = str2double(getenv('DEMO_POS_TOL')); if isnan(pos_tol), pos_tol = 1.0; end
ang_tol = str2double(getenv('DEMO_ANG_TOL')); if isnan(ang_tol), ang_tol = 10.0; end

nsteps = size(viaPoint, 2);
info = NCC_FMINCON_LOG(:, 1);
printf('[demo] opt.m finished in %.1f s: %d via-points, %d fmincon(sqp) solves (%d converged, %d hit iteration limit, %d other)\n', ...
       ncc_elapsed, nsteps, numel(info), sum(info == 101 | info == 104), sum(info == 103), sum(~ismember(info, [101 103 104])));

% Tip position of the optimised actuation, using the upstream forward kinematics fwk.m on the
% optimiser's own variables (x before the optional base correction x(7)-1 applied by opt.m).
x_opt = [x(1:6, :); x(7, :) + 1];
tip_fwk = zeros(3, nsteps);
eul_fwk = zeros(3, nsteps);
for n = 1:nsteps
  tip_fwk(:, n) = fwk(x_opt(:, n));
  eul_fwk(:, n) = [fwkeul_alpha(x_opt(1:6, n)); fwkeul_beta(x_opt(1:6, n)); fwkeul_gamma(x_opt(1:6, n))];
end
perr = sqrt(sum((tip_fwk - viaPoint).^2, 1));
target = set_angle(:);
aerr = rad2deg(abs(eul_fwk - target));
printf('[demo] target tip orientation (opt.m set_angle, rad): [%.4f %.4f %.4f]\n', target);
printf('[demo] tip position error (fwk.m vs via-points): RMS %.3f mm, max %.3f mm\n', sqrt(mean(perr.^2)), max(perr));
printf('[demo] tip orientation error (fwkeul_* vs set_angle): RMS [%.3f %.3f %.3f] deg, max %.3f deg\n', ...
       sqrt(mean(aerr.^2, 2)), max(aerr(:)));
printf('[demo] cable tensions range [%.3f, %.3f] N, sum max %.3f N; base insertion d in [%.2f, %.2f] mm\n', ...
       min(min(x(1:6, :))), max(max(x(1:6, :))), max(abs(sum(x(1:6, :), 1))), min(x(7, :)), max(x(7, :)));

% Tip from the upstream drawAnimation pass (includes the base offset after the correction).
derr = sqrt(sum((tip - viaPoint).^2, 1));
printf('[demo] drawAnimation tip vs via-points (after opt.m base correction d-1): RMS %.3f mm\n', sqrt(mean(derr.^2)));

csvwrite(fullfile(out_dir, 'actuation_x.csv'), x');
csvwrite(fullfile(out_dir, 'tip_fwk.csv'), [viaPoint' tip_fwk' rad2deg(eul_fwk')]);
for f = [1 2 3 7 520]
  if ishghandle(f)
    print(f, fullfile(out_dir, sprintf('figure_%d.png', f)), '-dpng', '-r80');
  end
end
printf('[demo] outputs written to %s\n', out_dir);

printf('[demo] PASS criteria: all solves converged, RMS tip error < %.2f mm, RMS orientation error < %.1f deg per angle\n', pos_tol, ang_tol);
ok = all(isfinite(x(:))) && all(ismember(info, [101 104])) && sqrt(mean(perr.^2)) < pos_tol && all(sqrt(mean(aerr.^2, 2)) < ang_tol);
if ok
  printf('[demo] RESULT: PASS\n');
else
  printf('[demo] RESULT: FAIL\n');
  exit(1);
end

