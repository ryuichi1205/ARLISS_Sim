function out = stage6_baseline_run(b)
%STAGE6_BASELINE_RUN 記録を取ったときと同じ条件で 1 本動かす（b.vars = {名前, 値; ...}、b.stopTime [s]）
arliss_sim_setup_ws();
if ~bdIsLoaded('ARLISS_Sim'), load_system(fullfile(arliss_root, 'ARLISS_Sim.slx')); end
in = Simulink.SimulationInput('ARLISS_Sim');
for i = 1:size(b.vars, 1), in = in.setVariable(b.vars{i, 1}, b.vars{i, 2}); end
in = in.setModelParameter('StopTime', num2str(b.stopTime));
in = in.setPostSimFcn(@arliss_postsim);
out = sim(in);
end
