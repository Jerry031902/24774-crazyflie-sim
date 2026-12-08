function c=native_pendulum_clearance(y,env,h)
% Isaac-compatible horizontal 7 cm body-envelope scoring, plus 3-D load/cable.
% Original legacy pendulum_clearance remains unchanged.
c=pendulum_clearance(y,env,h);
% Radius/half-height describe a vertical cylinder in the shared box scenes.
P=y(1:2)';d=min([P(1)-env.xlim(1),env.xlim(2)-P(1),P(2)-env.ylim(1),env.ylim(2)-P(2)]);box_distance=Inf;
for j=1:numel(env.obstacles)
 top=h.obstacle_height;if isfield(env,'obstacle_heights'),top=env.obstacle_heights(j);end
 if y(3)-h.body_half_height>top || y(3)+h.body_half_height<0,continue;end
 V=env.obstacles(j).vertices;W=circshift(V,-1,1);best=Inf;
 for i=1:size(V,1)
  ab=W(i,:)-V(i,:);u=max(0,min(1,((P-V(i,:))*ab')/(ab*ab')));best=min(best,norm(P-(V(i,:)+u*ab)));
 end
 if inpolygon(P(1),P(2),V(:,1),V(:,2)),best=-best;end
 d=min(d,best);
 box_distance=min(box_distance,best);
end
R=pendulum_rotation(y(7:10));extent=h.body_radius*hypot(R(3,1),R(3,2))+h.body_half_height*abs(R(3,3));
c.body=min([d-h.body_radius,y(3)-extent,h.ceiling-y(3)-extent]);
c.body_obstacle=box_distance-h.body_radius;
if h.load_mass==0,c.load=Inf;c.cable=Inf;c.floor_load=Inf;c.load_obstacle=Inf;c.cable_obstacle=Inf;end
c.minimum=min([c.body,c.load,c.cable]);
end
