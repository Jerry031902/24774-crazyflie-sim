function c = pendulum_clearance(y,env,h)
%PENDULUM_CLEARANCE Truth-only 3-D collision evaluation, never a Safety input.
% Obstacles are floor-standing polygon prisms. Aircraft uses an enclosing
% sphere against obstacles/walls and its tilted cylinder extent at the floor.
% Cable capsule has a spatial Lipschitz allowance between sampled points.
k=pendulum_kinematics(y,h);
n=max(2,ceil(h.length/.005)+1); s=linspace(0,1,n)';
points=[y(1:3)';k.load'; k.anchor'+s*(k.load-k.anchor)'];
[distance,obstacle_distance]=prism_distance(points,env,h);
body_bound=hypot(h.body_radius,h.body_half_height);
R=k.rotation; extent=h.body_radius*hypot(R(3,1),R(3,2))+h.body_half_height*abs(R(3,3));
c.body=min([distance(1)-body_bound,y(3)-extent,h.ceiling-y(3)-extent]);
c.load=min([distance(2)-h.load_radius,k.load(3)-h.load_radius,h.ceiling-k.load(3)-h.load_radius]);
spacing=h.length/(n-1);
floor_dist=min([points(3:end,3);h.ceiling-points(3:end,3)]);
c.cable=min(min(distance(3:end)),floor_dist)-h.cable_radius-spacing/2;
c.floor_load=k.load(3)-h.load_radius;
c.load_obstacle=obstacle_distance(2)-h.load_radius;
c.cable_obstacle=min(obstacle_distance(3:end))-h.cable_radius-spacing/2;
c.minimum=min([c.body,c.load,c.cable]);
end

function [d,obstacle_distance]=prism_distance(P,env,h)
obstacle_distance=inf(size(P,1),1);
d=min([P(:,1)-env.xlim(1),env.xlim(2)-P(:,1), ...
       P(:,2)-env.ylim(1),env.ylim(2)-P(:,2)],[],2);
for j=1:numel(env.obstacles)
    V=env.obstacles(j).vertices;W=circshift(V,-1,1);xy=inf(size(P,1),1);
    for i=1:size(V,1)
        ab=W(i,:)-V(i,:);ap=P(:,1:2)-V(i,:);
        u=max(0,min(1,(ap*ab')/(ab*ab')));
        xy=min(xy,sqrt(sum((ap-u.*ab).^2,2)));
    end
    inside=inpolygon(P(:,1),P(:,2),V(:,1),V(:,2));xy(inside)=-xy(inside);
    height=h.obstacle_height;
    if isfield(env,'obstacle_heights'), height=env.obstacle_heights(j); end
    z=max(-P(:,3),P(:,3)-height);
    signed=hypot(max(xy,0),max(z,0))+min(max(xy,z),0);
    obstacle_distance=min(obstacle_distance,signed);
    d=min(d,signed);
end
end
