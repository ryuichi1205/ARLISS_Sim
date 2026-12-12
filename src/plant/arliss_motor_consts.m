function M = arliss_motor_consts(mo)
%ARLISS_MOTOR_CONSTS Pololu 仕様値から DC モータ定数を求める（モータ軸基準、インダクタンス無視）
%  R: ストール電流から / Ke: 無負荷速度から / Kt: ストールトルクから（ギア効率を含む実効値）
%  T_fric: 無負荷電流で釣り合う摩擦トルク
%#codegen
R  = mo.V_rated / mo.I_stall;
w_nl_motor = mo.rpm_noload * 2*pi/60 * mo.gear;
Ke = (mo.V_rated - R*mo.I_noload) / w_nl_motor;
Kt = mo.T_stall_Nm / (mo.gear * (mo.I_stall - mo.I_noload));
M = struct('R', R, 'Ke', Ke, 'Kt', Kt, 'T_fric', Kt * mo.I_noload);  % codegen: 一括定義
end
