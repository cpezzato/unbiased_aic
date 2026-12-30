function res = run_matlab_sim(script, isUnbiased, nSamples, dataset)
  % Runs an upstream MATLAB script from matlab/ unchanged except for:
  %  - the isUnbiased switch (set from the argument),
  %  - clear all / close all / clc removed (they would wipe this driver),
  %  - everything from '%% Graphics' on dropped (MATLAB-only plot options),
  %  - optionally n_samples capped and the .mat dataset swapped
  %    (statistical_analysis only; upstream hardcodes randomized_data_no_collision,
  %    the paper's collision rows use randomized_data_collision.mat).
  txt = fileread(script);
  txt = regexprep(txt, 'isUnbiased\s*=\s*\d\s*;', sprintf('isUnbiased = %d;', isUnbiased), 'once');
  txt = regexprep(txt, '(?m)^\s*(clear all|close all|clc)\s*$', '');
  g = strfind(txt, '%% Graphics');
  if ~isempty(g), txt = txt(1:g(1)-1); end
  if nargin < 4, dataset = 'randomized_data_no_collision'; end
  if nargin < 3 || nSamples <= 0, nSamples = 1e9; end
  txt = strrep(txt, 'load(''randomized_data_no_collision'')', ...
    sprintf('load(''%s''); n_samples = min(n_samples, %d);', dataset, nSamples));
  eval(txt);
  res = struct();
  if exist('E_ss', 'var')
    res.n = n_samples;
    res.e_ss = avg_e_ss; res.overshoot = avg_overshoot;
    res.rmse = avg_RMSE; res.t_settling = avg_t_settling;
    % upstream averages NaN settling times (not settled within 0.5 % by t=20 s) into NaN;
    % also report the mean over the settled tasks and their count
    ok = ~isnan(t_settling(1:n_samples));
    res.t_settling_valid = mean(t_settling(ok)); res.n_settled = sum(ok);
  else
    res.n = 1;
    res.e_ss = sum(abs(mu_d - q(:,end)))/2;
    res.rmse = (sqrt(mean((q(1,:)-mu(1,:)).^2)) + sqrt(mean((q(2,:)-mu(2,:)).^2)))/2;
    res.q_end = q(:,end); res.mu_d = mu_d;
    res.u_end = u(:,end);
    % save a trace for plotting
    res.t = (0:size(q,2)-1) * h; res.q = q; res.mu = mu; res.u = u;
    res.q1_4s = q(1,4000); res.mu1_4s = mu(1,4000);
  end
end
