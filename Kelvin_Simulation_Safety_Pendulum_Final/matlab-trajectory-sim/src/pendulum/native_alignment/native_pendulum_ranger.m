function raw=native_pendulum_ranger(y,env,h,manifest)
% Same 49-ray/body-frame cone geometry as Isaac, analytical prism intersection.
% Floor/ceiling and tilt are retained. No load/cable occlusion or PhysX model.
R=pendulum_rotation(y(7:10));names={'front','left','back','right'};raw=32767*ones(4,1);
A=env.edges(:,1:2);E=env.edges(:,3:4)-A;
height=h.ceiling*ones(size(A,1),1);index=5;
for j=1:numel(env.obstacles)
 count=size(env.obstacles(j).vertices,1);z=h.obstacle_height;
 if isfield(env,'obstacle_heights'),z=env.obstacle_heights(j);end
 height(index:index+count-1)=z;index=index+count;
end
for i=1:4
 origin=y(1:3)+R*manifest.origins.(names{i})(:);
 rays=manifest.rays.(names{i})*R';dx=rays(:,1)';dy=rays(:,2)';dz=rays(:,3)';
 W=A-origin(1:2)';den=E(:,2)*dx-E(:,1)*dy;
 t=(W(:,1).*E(:,2)-W(:,2).*E(:,1))./den;
 s=(W(:,1)*dy-W(:,2)*dx)./den;
 z=origin(3)+t.*dz;
 t(abs(den)<1e-12 | t<0 | s<0 | s>1 | z<0 | z>height)=Inf;
 best=min(t(:));
 for level=[0,h.ceiling]
  hit=(level-origin(3))./dz;hit(abs(dz)<1e-12 | hit<0)=Inf;
  best=min(best,min(hit));
 end
 % Finite-height obstacle top faces are visible to tilted cones.
 for j=1:numel(env.obstacles)
  top=h.obstacle_height;if isfield(env,'obstacle_heights'),top=env.obstacle_heights(j);end
  hit=(top-origin(3))./dz;X=origin(1)+hit.*dx;Y=origin(2)+hit.*dy;
  V=env.obstacles(j).vertices;inside=inpolygon(X,Y,V(:,1),V(:,2));
  hit(abs(dz)<1e-12 | hit<0 | ~inside)=Inf;best=min(best,min(hit));
 end
 if isfinite(best) && best<=manifest.model.ranger_max_m
  mm=1000*max(0,best);rounded=round(mm);
  if abs(mm-floor(mm)-.5)<1e-10,rounded=2*round(mm/2);end
  raw(i)=rounded;
 end
end
end
