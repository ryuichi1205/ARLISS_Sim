function tests = test_stage6_baseline
%TEST_STAGE6_BASELINE 段階⑥（降下）を足しても、既定の設定の走行の記録は 1 行も変わらないこと
%  記録（tests/data/stage6_baseline.mat）は、降下を足す前のモデルで取ったもの。作り直すには makeBaseline を呼ぶ
tests = functiontests(localfunctions);
end

function testDefaultRunsUnchanged(tc)
S = load(fullfile(arliss_root, 'tests', 'data', 'stage6_baseline.mat'));
for k = 1:numel(S.B)
    out = stage6_baseline_run(S.B(k));
    names = S.B(k).simlog.Properties.VariableNames;
    verifyEqual(tc, out.simlog{:, names}, S.B(k).simlog{:, :}, S.B(k).name);
end
end
