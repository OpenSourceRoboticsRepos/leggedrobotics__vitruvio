% Prints a compact result summary of the Vitruvio run and a PASS/FAIL line.
r = results.(classSelection).(task)(1); mp = r.metaParameters;
legs = {'LF','RF','LH','RH'}; legs = legs(1:legCount);
fprintf('\n[demo] ===== %s %s : nominal leg (joints HAA HFE KFE) =====\n', classSelection, task);
ok = true;
for k = 1:numel(legs)
  L = legs{k};
  fprintf('[demo] %s  links [m] %s | max |tau| [Nm] %s | max qdot [rad/s] %s | max P [W] %s | E_mech [J/cycle] %s\n', L, ...
    mat2str(r.(L).linkLengths(1,:), 4), mat2str(mp.jointTorqueMax.(L)(1,:), 4), mat2str(mp.qdotMax.(L)(1,:), 4), ...
    mat2str(mp.jointPowerMax.(L)(1,:), 4), mat2str(mp.mechEnergyPerCycle.(L)(1,:), 4));
  ok = ok && all(isfinite(mp.jointTorqueMax.(L)(:))) && all(mp.jointTorqueMax.(L)(:) > 0);
end
if isfield(mp, 'CoT') && isfield(mp.CoT, 'total'), fprintf('[demo] mechanical cost of transport (nominal): %.4f\n', mp.CoT.total); end
optLegs = {};
for k = 1:numel(legs)
  if isfield(r.(legs{k}), 'linkLengthsOpt'), optLegs{end+1} = legs{k}; end
end
for k = 1:numel(optLegs)
  L = optLegs{k};
  fprintf('[demo] ===== GA-optimized leg %s =====\n', L);
  fprintf('[demo] %s  links nominal %s -> optimized %s [m]\n', L, mat2str(r.(L).linkLengths(1,:), 4), mat2str(r.(L).linkLengthsOpt(1,:), 4));
  fprintf('[demo] %s  max |tau| [Nm] %s -> %s\n', L, mat2str(mp.jointTorqueMax.(L)(1,:), 4), mat2str(mp.jointTorqueMaxOpt.(L)(1,:), 4));
  fprintf('[demo] %s  max P [W] %s -> %s\n', L, mat2str(mp.jointPowerMax.(L)(1,:), 4), mat2str(mp.jointPowerMaxOpt.(L)(1,:), 4));
  fprintf('[demo] %s  E_mech [J/cycle] %s -> %s\n', L, mat2str(mp.mechEnergyPerCycle.(L)(1,:), 4), mat2str(mp.mechEnergyPerCycleOpt.(L)(1,:), 4));
  fprintf('[demo] %s  sum|tau| (penalty term totalTorque): %.1f -> %.1f Nm*samples (%+.1f %%)\n', L, ...
    sum(abs(r.(L).jointTorque(:))), sum(abs(r.(L).jointTorqueOpt(:))), ...
    100*(sum(abs(r.(L).jointTorqueOpt(:)))/sum(abs(r.(L).jointTorque(:))) - 1));
  fprintf('[demo] %s  best normalized penalty: %.4f (<1 = better than nominal)\n', L, r.(L).penaltyMinOpt);
  ok = ok && isfinite(r.(L).penaltyMinOpt) && r.(L).penaltyMinOpt < 1;
end
if ok, fprintf('[demo] RESULT: PASS\n'); else, fprintf('[demo] RESULT: FAIL\n'); end
