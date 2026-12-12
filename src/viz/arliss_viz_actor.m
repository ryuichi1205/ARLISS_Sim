function a = arliss_viz_actor(world, name, M, parent, twoSided)
%ARLISS_VIZ_ACTOR メッシュ M（arliss_viz_assets の形）から 3D のアクターを作って world に足す
%  parent：親のアクター（[] なら世界の直下）。twoSided：裏からも見せるか
%  座標は右手系・z 上（CoordinateSystem = 'MATLAB'）
%  sim3d の面は 0 始まりの番号で、外から見て時計回り（createShape の箱で確かめた）。なので並びを入れ替えて 1 引く
if nargin < 5, twoSided = false; end
a = sim3d.Actor(ActorName=name);
a.CoordinateSystem = 'MATLAB';
a.Mobility = sim3d.utils.MobilityTypes.Movable;     % 既定は Static で、実行中に動かせない
if ~isempty(M)
    createMesh(a, M.V, M.N, M.F(:, [1 3 2]) - 1, zeros(size(M.V, 1), 2), M.C .^ 2.2);   % 色は明るく出るので、ガンマをかけて渡す
    a.VertexBlend = 1;                 % 頂点の色をそのまま使う
    a.TwoSided = twoSided;
    a.Metallic = 0; a.Specular = 0.1; a.Shininess = 0.2;
    a.Shadows = true;
end
if isempty(parent), add(world, a); else, add(world, a, parent); end
end
