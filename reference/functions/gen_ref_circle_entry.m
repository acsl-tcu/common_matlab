function ref = gen_ref_circle_entry(param)
% 静止点 start から entry 秒かけて滑らかに円軌道へ入るリファレンス
% 単機牽引用: 6階微分まで解析的に計算し，28次元 [p;yaw](0階)～(6階) を返す．
%   xd = start + s(t)*(circle(t) - start),  s : 13次多項式 (両端で6階微分まで0)
% 微分済みなので TIME_VARYING_REFERENCE の第3引数 (微分階数) は付けないこと．
% 例: TIME_VARYING_REFERENCE(agent,{"gen_ref_circle_entry",{"freq",10,"center",[0;0;1.5],"radius",1,"start",[0;0;1.5]}})
arguments
    param.freq = 10 % 周期 [s]
    param.center = [0; 0; 1] % 円の中心
    param.radius = 1.0 % 半径
    param.phase = -pi % 位相
    param.start = [0; 0; 1] % flight 開始時の目標位置 (takeoff の終端)
    param.start_yaw = 0 % flight 開始時の目標yaw角．円に入るまでに0へ戻す
    param.entry = 10 % 円に入るまでの時間 [s]
end
center = param.center(:);
start = [param.start(:); param.start_yaw];
w = 2 * pi / param.freq;
ref = @(t) circle_entry(t, w, center, param.radius, param.phase, start, param.entry);
end

function xd = circle_entry(t, w, center, r, phase, start, te)
order = 6;
circle = zeros(4, order + 1);
for k = 0:order
    circle(1, k + 1) = r * w ^ k * cos(w * t + phase + k * pi / 2);
    circle(2, k + 1) = r * w ^ k * sin(w * t + phase + k * pi / 2);
end
circle(1:3, 1) = circle(1:3, 1) + center;
if t >= te
    xd = circle(:);
    return
end
s = smoothstep13(t, te, order);
d = circle;
d(:, 1) = d(:, 1) - start;
xd = zeros(4, order + 1);
for n = 0:order % 積の微分 (ライプニッツ則)
    for k = 0:n
        xd(:, n + 1) = xd(:, n + 1) + nchoosek(n, k) * s(k + 1) * d(:, n - k + 1);
    end
end
xd(:, 1) = xd(:, 1) + start;
xd = xd(:);
end

function s = smoothstep13(t, te, order)
% 0 -> 1 の13次多項式とその order 階までの時間微分
tau = max(t, 0) / te;
s = zeros(1, order + 1);
for i = 0:6
    c = nchoosek(6 + i, i) * nchoosek(13, 6 - i) * (-1) ^ i;
    n = 7 + i; % tau の次数
    for k = 0:order
        s(k + 1) = s(k + 1) + c * prod(n - k + 1:n) * tau ^ (n - k) / te ^ k;
    end
end
end
