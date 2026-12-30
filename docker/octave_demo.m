% Headless Octave demo of the paper's 2-DOF simulation study (matlab/).
%  1) active_inference_2DOF.m: one reaching task with a 3 s collision (AIC vs u-AIC)
%  2) statistical_analysis.m : N random reaching tasks without collision
%     (randomized_data_no_collision.mat), avg steady-state error, overshoot,
%     belief RMSE and settling time for AIC vs u-AIC.
addpath('/ws/src/unbiased_aic/docker/octave_shims');
addpath('/ws/src/unbiased_aic/docker');
cd('/ws/src/unbiased_aic/matlab');
N = str2double(getenv('N_SAMPLES')); if isnan(N), N = 20; end
seed = 42; randn('state', seed); rand('state', seed);
outdir = getenv('OUT_DIR'); if isempty(outdir), outdir = '/tmp/out'; end
if ~exist(outdir, 'dir'), mkdir(outdir); end
names = {'AIC', 'u-AIC'};

printf('[demo] === active_inference_2DOF.m (q0=[-pi/2 0], mu_d=[-0.2 0.3], collision 2-5 s) ===\n');
single = cell(1,2);
for v = 0:1
  tic; r = run_matlab_sim('active_inference_2DOF.m', v); dt = toc;
  single{v+1} = r;
  printf('[demo] %-5s q_end=[% .4f % .4f]  mu_d=[% .4f % .4f]  |e_ss|=%.5f rad  belief RMSE=%.5f  (%.1f s)\n', ...
    names{v+1}, r.q_end, r.mu_d, r.e_ss, r.rmse, dt);
end
% save traces (t, q1, mu1, u1 for AIC and u-AIC) as CSV instead of a plot
r0 = single{1}; r1 = single{2}; n = numel(r0.t);
M = [r0.t(:), r0.q(1,1:n)', r0.mu(1,1:n)', r0.u(1,1:n)', r1.q(1,1:n)', r1.mu(1,1:n)', r1.u(1,1:n)'];
fid = fopen(fullfile(outdir, 'active_inference_2DOF.csv'), 'w');
fprintf(fid, 't,aic_q1,aic_mu1,aic_u1,uaic_q1,uaic_mu1,uaic_u1\n'); fclose(fid);
dlmwrite(fullfile(outdir, 'active_inference_2DOF.csv'), M(1:10:end,:), '-append');
printf('[demo] AIC   at t=4 s (blocked): q1=%.3f  mu1=%.3f  (paper: -0.355 / -0.304, belief biased to goal)\n', r0.q1_4s, r0.mu1_4s);
printf('[demo] u-AIC at t=4 s (blocked): q1=%.3f  mu1=%.3f  (belief follows the true state)\n', r1.q1_4s, r1.mu1_4s);

printf('\n[demo] === statistical_analysis.m (%d of 100 randomized reaching tasks per row) ===\n', N);
printf('[demo] paper Table I:      e_ss[rad]  ts[s]  os[%%]  RMSE[rad]\n');
printf('[demo]   AIC               2.82e-05   3.70    0.12   0.042\n');
printf('[demo]   u-AIC             0.0058     5.15    8.44   4.43e-4\n');
printf('[demo]   AIC + coll.       6.07e-05   5.04   43.90   0.1695\n');
printf('[demo]   u-AIC + coll.     0.0053     5.86   11.65   4.92e-04\n');
datasets = {'randomized_data_no_collision', 'randomized_data_collision'};
rows = {'AIC', 'u-AIC', 'AIC + coll.', 'u-AIC + coll.'};
stats = cell(1,4);
for d = 1:2
  for v = 0:1
    k = 2*(d-1) + v + 1;
    tic; s = evalc('r = run_matlab_sim(''statistical_analysis.m'', v, N, datasets{d});'); dt = toc;
    stats{k} = r;
    printf('[demo] replicated %-14s %.2e   %.2f  %6.2f   %.3g   (n=%d, %.0f s; ts over %d settled tasks: %.2f s)\n', ...
      rows{k}, r.e_ss, r.t_settling, r.overshoot, r.rmse, r.n, dt, r.n_settled, r.t_settling_valid);
    fflush(stdout);
  end
end

% Pass criteria = the paper's qualitative claims (Table I / Sec. VI-A):
%  - both controllers reach the goal (e_ss < 0.01 rad),
%  - u-AIC belief RMSE >= 10x lower than AIC (paper: two orders of magnitude),
%  - with collisions, AIC overshoot > u-AIC overshoot (paper: ~4x),
%  - single run: AIC belief biased while blocked, u-AIC belief within 0.01 rad of q.
verdict = {'FAIL','PASS'};
c1 = all(cellfun(@(r) r.e_ss, stats) < 0.01);
c2 = stats{1}.rmse > 10*stats{2}.rmse && stats{3}.rmse > 10*stats{4}.rmse;
c3 = stats{3}.overshoot > stats{4}.overshoot;
c4 = abs(r0.q1_4s - r0.mu1_4s) > 0.02 && abs(r1.q1_4s - r1.mu1_4s) < 0.01;
ok = c1 && c2 && c3 && c4;
printf('[demo] checks: e_ss<0.01 all rows: %d | RMSE ratio AIC/u-AIC: %.0fx (no coll), %.0fx (coll) >=10: %d | overshoot AIC+coll %.1f%% > u-AIC+coll %.1f%%: %d | biased AIC belief while blocked: %d\n', ...
  c1, stats{1}.rmse/stats{2}.rmse, stats{3}.rmse/stats{4}.rmse, c2, stats{3}.overshoot, stats{4}.overshoot, c3, c4);
printf('[demo] Octave check: %s\n', verdict{ok+1});
fid = fopen(fullfile(outdir, 'octave_result.txt'), 'w'); fprintf(fid, '%d\n', ok); fclose(fid);
