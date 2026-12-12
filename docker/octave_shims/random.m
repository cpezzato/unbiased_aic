function r = random(name, a, b, varargin)
  % Minimal replacement for the Statistics Toolbox / Octave statistics-pkg
  % random(): only the 'norm' distribution used by the upstream scripts.
  switch lower(name)
    case {'norm', 'normal'}
      r = a + b .* randn(varargin{:});
    otherwise
      error('random shim: distribution "%s" not supported', name);
  end
end
