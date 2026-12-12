function L = arliss_landing_draw(hourLocal, seed, LP)
%ARLISS_LANDING_DRAW シード指定で乱数を引いて着地点を決める（同じシードなら同じ着地点）
rs = RandStream('twister', 'Seed', seed);
L = arliss_landing_point(hourLocal, rand(rs, 1, 3), LP);
end
