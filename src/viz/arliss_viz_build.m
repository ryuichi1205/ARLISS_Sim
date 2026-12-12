function arliss_viz_build(World, Actor)
%ARLISS_VIZ_BUILD 3D の世界に、機体・パラシュート・地面・コーンなどを置く
%  Simulink の「Simulation 3D Actor」ブロック（Viz/On/Scene）の初期化スクリプトから呼ばれる
%  World：世界、Actor：そのブロックのアクター（全部の親）
%  動かす部品の名前（Rover, WheelL, WheelR, Chute, Lines, Env, Stabi, Ground）は、ブロックの入力の名前と対応している
A = arliss_viz_assets();
Actor.CoordinateSystem = 'MATLAB';
two = @(n) any(strcmp(n, A.twoSided));

f = arliss_viz_actor(World, 'Far', A.far, Actor); f.Translation = [0 0 0.02];
arliss_viz_actor(World, 'Ground', A.ground, Actor);
z0 = arliss_viz_height(0, 0);
c = arliss_viz_actor(World, 'Cone', A.cone, Actor); c.Translation = [0 0 z0];           % ゴール＝原点
b = arliss_viz_actor(World, 'ConeBase', A.coneBase, Actor); b.Translation = [0 0 z0 + 0.02];

rover = arliss_viz_actor(World, 'Rover', [], Actor);
arliss_viz_actor(World, 'Body', A.body, rover);
wl = arliss_viz_actor(World, 'WheelL', A.wheelL, rover); wl.Translation = [0 A.wheelY(1) A.wheelR_m];
wr = arliss_viz_actor(World, 'WheelR', A.wheelR, rover); wr.Translation = [0 A.wheelY(2) A.wheelR_m];
arliss_viz_actor(World, 'Stabi', A.stabi, rover, two('stabi'));

arliss_viz_actor(World, 'Chute', A.chute, Actor, two('chute'));
arliss_viz_actor(World, 'Lines', A.lines, Actor, two('lines'));
e = arliss_viz_actor(World, 'Env', A.envelope, Actor, two('envelope')); e.Transparency = 0.45;
end
