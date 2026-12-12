function S = stepinfo(y, t, yfinal, varargin)
  % Minimal replacement for MATLAB Control Toolbox stepinfo(y,t,yfinal,...)
  % (Octave's control package has no stepinfo). Computes Overshoot [%] and
  % SettlingTime [s] for a response starting at y(1) (= 0 in the upstream
  % script), following the MATLAB definitions:
  %   Overshoot    = 100 * max(0, max(sign*(y - yfinal))) / |yfinal - y0|
  %   SettlingTime = first time after which |y - yfinal| <= thr*|yfinal - y0|
  thr = 0.02;
  for k = 1:2:numel(varargin)
    if strcmpi(varargin{k}, 'SettlingTimeThreshold'), thr = varargin{k+1}; end
  end
  y = y(:); t = t(:);
  n = min(numel(y), numel(t)); y = y(1:n); t = t(1:n);
  y0 = y(1);
  span = abs(yfinal - y0);
  s = sign(yfinal - y0); if s == 0, s = 1; end
  if span == 0
    S.Overshoot = 0;
  else
    S.Overshoot = 100 * max(0, max(s * (y - yfinal))) / span;
  end
  err = abs(y - yfinal);
  outside = find(err > thr * span);
  if isempty(outside)
    S.SettlingTime = t(1);
  elseif outside(end) == n
    S.SettlingTime = NaN;
  else
    S.SettlingTime = t(outside(end) + 1);
  end
end
