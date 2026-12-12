function LP = arliss_landing_params()
%ARLISS_LANDING_PARAMS 風と着地点のモデルの定数（段階③）
%  出典: [本番1回目] = 1回目本番.CSV から求めた値 / [仮定] = 前運営代表の話「ゴールから 3〜8 km、朝は弱く午後は強い」に合わせて置いた値
LP.siteLat    = 40.875445;     % [本番1回目] 射場（打ち上げ直前の GNSS）
LP.siteLng    = -119.123453;
LP.tDescent   = 463;           % [本番1回目] パラシュート降下時間 [s]（対地 約 2520 m / 5.44 m/s）
LP.windToDeg0 = 52;            % [本番1回目] 流された向き（風下の方位、真方位）＝南西の風
LP.hourKnots  = [7 11.05 15];  % 現地時刻 [h]
LP.speedKnots = [2 5.6 14];    % 風速 [m/s]：11:03 の 5.6 は [本番1回目]、7 時・15 時は [仮定]
LP.gustFrac   = 0.2;           % [仮定] 風速の乱れ ±20%
LP.dirSpread  = 30;            % [仮定] 風向のばらつき ±30°
end
