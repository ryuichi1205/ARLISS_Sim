function rt(varargin)
%RT テストを流して結果の要約だけ表示する（rt('tests/test_x.m') / rt('tests')）
txt = evalc('r = runtests(varargin{:});'); %#ok<NASGU>
T = table(r);
fprintf('%d passed, %d failed, %d incomplete\n', sum(T.Passed), sum(T.Failed), sum(T.Incomplete));
bad = T(~T.Passed,:);
for i = 1:height(bad)
    fprintf('  NG: %s\n', bad.Name{i});
    if i > 1, continue; end   % 詳細は最初の1件だけ
    d = r(strcmp({r.Name}, bad.Name{i})).Details;
    if isfield(d,'DiagnosticRecord') && ~isempty(d.DiagnosticRecord)
        rep = d.DiagnosticRecord(1).Report; fprintf('%s\n', rep(1:min(end,1500)));
    end
end
end
