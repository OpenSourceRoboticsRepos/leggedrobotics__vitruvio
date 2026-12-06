function [xbest, fbest, exitflag, output, population, scores] = ga(fun, nvars, A, b, Aeq, beq, lb, ub, nonlcon, intcon, opts)
% Simple bound-constrained genetic algorithm that mirrors MATLAB's ga defaults
% (Global Optimization Toolbox) as far as Vitruvio uses them:
%   creation   : gacreationuniform  -> uniform random population inside [lb, ub]
%   scaling    : fitscalingrank     -> rank scaling 1/sqrt(rank)
%   selection  : selectionstochunif -> stochastic universal sampling
%   elite      : ceil(0.05*PopulationSize) best individuals copied
%   crossover  : 0.8 of non-elite children, crossoverintermediate (MATLAB's default
%                when bounds are given), ratio 1
%   mutation   : mutationadaptfeasible approximated by Gaussian steps whose scale
%                adapts (x2 after an improvement, /2 after a stall) and are clipped
%                to the bounds
%   stopping   : MaxGenerations or MaxStallGenerations
% Linear and nonlinear constraints and integer variables are not supported.
  if nargin < 11 || isempty(opts), opts = optimoptions('ga'); end
  P = opts.PopulationSize; G = opts.MaxGenerations;
  lb = lb(:)'; ub = ub(:)'; span = ub - lb;
  nElite = opts.EliteCount; if isempty(nElite), nElite = ceil(0.05*P); end
  nXover = round(opts.CrossoverFraction*(P - nElite)); nMut = P - nElite - nXover;
  pop = lb + rand(P, nvars).*span;
  scores = evalpop(fun, pop); funccount = P;
  [fbest, ib] = min(scores); xbest = pop(ib,:);
  scale = 1; stall = 0; gen = 0;
  if ~strcmpi(opts.Display, 'off')
    fprintf('\n                                  Best           Mean      Stall\n');
    fprintf('Generation  Func-count         f(x)           f(x)    Generations\n');
    fprintf('%5d %12d %16.6g %14.6g %7d\n', 0, funccount, fbest, mean(scores(isfinite(scores))), 0);
  end
  for gen = 1:G
    [~, order] = sort(scores); expn = zeros(P,1); expn(order) = 1./sqrt(1:P);
    expn = P*expn/sum(expn);
    parents = stochunif(expn, 2*nXover + nMut);
    kids = zeros(P, nvars);
    kids(1:nElite,:) = pop(order(1:nElite),:);
    k = nElite;
    for c = 1:nXover
      p1 = pop(parents(2*c-1),:); p2 = pop(parents(2*c),:);
      k = k + 1; kids(k,:) = p1 + rand(1,nvars).*(p2 - p1);
    end
    for c = 1:nMut
      p = pop(parents(2*nXover + c),:);
      k = k + 1; kids(k,:) = min(max(p + scale*0.1*span.*randn(1,nvars), lb), ub);
    end
    pop = kids; scores = evalpop(fun, pop); funccount = funccount + P;
    [fgen, ib] = min(scores);
    if fgen < fbest - opts.FunctionTolerance*max(1,abs(fbest))
      fbest = fgen; xbest = pop(ib,:); stall = 0; scale = min(scale*2, 1);
    else
      stall = stall + 1; scale = scale/2;
    end
    if ~strcmpi(opts.Display, 'off')
      fprintf('%5d %12d %16.6g %14.6g %7d\n', gen, funccount, fbest, mean(scores(isfinite(scores))), stall);
    end
    if stall >= opts.MaxStallGenerations, break; end
  end
  exitflag = 0; population = pop;
  output = struct('problemtype', 'boundconstraints', 'generations', gen, ...
                  'funccount', funccount, 'message', 'Octave ga stand-in: max generations / stall', ...
                  'maxconstraint', 0);
end
function s = evalpop(fun, pop)
  s = zeros(size(pop,1),1);
  for i = 1:size(pop,1)
    s(i) = fun(pop(i,:));
    if isnan(s(i)), s(i) = Inf; end
  end
end
function idx = stochunif(expn, n)
  wheel = cumsum(expn)/sum(expn); step = 1/n; pos = rand*step + (0:n-1)*step;
  idx = zeros(n,1); j = 1;
  for i = 1:n
    while wheel(j) < pos(i), j = j + 1; end
    idx(i) = j;
  end
  idx = idx(randperm(n));
end
