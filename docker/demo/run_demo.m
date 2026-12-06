% Headless Octave driver for Vitruvio. It reads the upstream main.m, switches a
% few toggles through regexprep (no upstream file is modified) and evaluates it.
% Environment variables:
%   VITRUVIO_DATASET   ANYmalBear_fastTrot (default) | mini_pronk | hopper_hop
%   VITRUVIO_OPTIMIZE  1 (default) runs the GA link-length optimization of leg LF
%   VITRUVIO_POP, VITRUVIO_GEN  GA population / generations (default 10 / 10, as in main.m)
%   VITRUVIO_PLOTS     1 also runs the upstream joint data plotting (invisible figures, not saved)
%   VITRUVIO_SEED      RNG seed (default 1)
warning('off', 'all');
repo = getenv('VITRUVIO_ROOT'); if isempty(repo), repo = '/vitruvio'; end
compat = fullfile(repo, 'docker', 'octave_compat');
addpath(genpath(fullfile(repo, 'scripts'))); addpath(fullfile(repo, 'data', 'importedMotionData'));
addpath(fullfile(repo, 'data', 'struct2csv')); addpath(compat);   % compat first in path
cd(repo);
envnum = @(n, d) ifelse_(isempty(getenv(n)), d, str2double(getenv(n)));
dataset  = getenv('VITRUVIO_DATASET'); if isempty(dataset), dataset = 'ANYmalBear_fastTrot'; end
doOpt    = envnum('VITRUVIO_OPTIMIZE', 1);
pop      = envnum('VITRUVIO_POP', 10);
gens     = envnum('VITRUVIO_GEN', 10);
doPlots  = envnum('VITRUVIO_PLOTS', 0);
seed     = envnum('VITRUVIO_SEED', 1);
rand('seed', seed); randn('seed', seed); rand('state', seed); randn('state', seed);
set(0, 'defaultfigurevisible', 'off');


src = fileread(fullfile(repo, 'main.m'));
rep = @(s, pat, val) regexprep(s, pat, val, 'once', 'lineanchors');
src = rep(src, '^clear all;', '');
src = rep(src, '^close all;', '');
src = rep(src, '^clc;', '');
src = rep(src, '^(\s*viewPlots\.motionData\s*=)\s*\w+;', sprintf('$1 %s;', 'false'));
src = rep(src, '^(\s*viewPlots\.jointDataPlot\s*=)\s*\w+;', sprintf('$1 %s;', tf_(doPlots)));
src = rep(src, '^(\s*optimizationProperties\.viz\.displayBestCurrentDesign\s*=)\s*\w+;', '$1 false;');
src = rep(src, '^(\s*optimizationProperties\.runOptimization\s*=)\s*\w+;', sprintf('$1 %s;', tf_(doOpt)));
src = rep(src, '^(\s*optimizationProperties\.options\.maxGenerations\s*=)\s*\w+;', sprintf('$1 %d;', gens));
src = rep(src, '^(\s*optimizationProperties\.options\.populationSize\s*=)\s*\w+;', sprintf('$1 %d;', pop));
for d = {'ANYmalBear_fastTrot', 'mini_pronk', 'hopper_hop'}
  src = rep(src, ['^(\s*dataSelection\.' d{1} '\s*=)\s*\w+;'], sprintf('$1 %s;', tf_(strcmp(d{1}, dataset))));
end
if strcmp(dataset, 'hopper_hop'), src = rep(src, '^(legCount\s*=)\s*\d+;', '$1 1;'); end
test_rnea();
fprintf('[demo] dataset=%s optimize=%d pop=%d gen=%d seed=%d\n', dataset, doOpt, pop, gens, seed);
t0 = tic;
eval(src);
fprintf('[demo] simulation wall time: %.1f s\n', toc(t0));
run(fullfile(repo, 'docker', 'demo', 'summarize.m'));
