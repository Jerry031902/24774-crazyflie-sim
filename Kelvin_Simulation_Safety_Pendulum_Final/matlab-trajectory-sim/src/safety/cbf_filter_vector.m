function [u,info] = cbf_filter_vector(data,x,psi,nominal,ground_velocity,now,p,previous_world,enforce_next_cone)
%CBF_FILTER_VECTOR Observed-cone 2-D QP union with common barrier constraints.
% Speed and acceleration discs use inscribed polygons; actual unsaturated
% plant predictions therefore remain valid. No map or ground-truth obstacle.
u=nominal;
% The false branch is ONLY a post-hoc constraint attribution experiment.
% The deployed dispatcher always uses true; it is not an approved relaxation.
if nargin<9,enforce_next_cone=true;end
info=struct('checked',false,'active',false,'feasible',true,'reason','', ...
    'scale',1,'h',nan(4,1),'next_h',nan(4,1),'residual',nan(4,1), ...
    'look',false(4,1),'T',NaN,'gamma',NaN,'stationary_mode',false);
probe=primary_monitor(data,x,psi,nominal,0,ground_velocity,now,p);
if probe.trip && ~ismember(probe.reason,{'stopping_distance','unobserved_direction'})
    info.feasible=false;info.reason=probe.reason;return
end
c=p.safety.cbf;tol=c.tolerance;tau=max(p.tau,p.dt);beta=p.dt/tau;
speed=norm(nominal); nominal_world=rot2d(psi)*nominal;
drift=ground_velocity-x(3:4);base=(1-beta)*x(3:4)+drift;
bound=min(p.v_max,max([p.nav.v_cruise,p.nav.v_follow,p.safety.hold_speed,speed]));
V=max(bound,norm(x(3:4)))+norm(drift);
T=max(tau-p.dt,stopping_distance(V,p)/max(V,eps));gamma=1-exp(-c.rate*p.dt);
info.checked=true;info.T=T;info.gamma=gamma;info.look=true(4,1);
axes=[1 0;0 1;-1 0;0 -1]*rot2d(data.frame.psi)';half=p.ranger.fov/2;
ranges=min(data.ranges,p.ranger.range_max);
sigma=p.ranger.noise+p.ranger.noise_rel*ranges;
available=ranges+p.ranger.offset(:)*cos(half)-p.radius-p.safety.margin-p.safety.noise_sigma*sigma;
A=[];b=[];supports=cell(4,1);gap=zeros(4,1);
for i=1:4
    n=axes(i,:);q=[-n(2),n(1)];
    R=[n+sin(half)*q;n-sin(half)*q;cos(half)*n+sin(half)*q;cos(half)*n-sin(half)*q;0 0];
    supports{i}=R;closing=max(R*ground_velocity);
    gap(i)=available(i)-max(R*(x(1:2)-data.frame.pos));
    info.h(i)=gap(i)-T*closing;
    if info.h(i)<-tol
        info.feasible=false;info.reason='cbf_outside_set';return
    end
    rhs=gamma*gap(i)+(1-gamma)*T*closing;
    A=[A;(T+p.dt)*beta*R]; %#ok<AGROW>
    b=[b;rhs-(T+p.dt)*R*base]; %#ok<AGROW>
end
% Inscribed polygon: vertices include the body axes. Its intersection is
% contained in each actual norm ball; it does not increase actuator bounds.
angles=(0:c.polygon_sides-1)'*2*pi/c.polygon_sides+pi/c.polygon_sides;
N=[cos(angles),sin(angles)];inset=cos(pi/c.polygon_sides);
Nspeed=N;Nacc=N;
aligned=endsWith(c.variant,'_aligned') || endsWith(c.variant,'_guarded');
if aligned
    Nspeed=N*rot2d(atan2(nominal_world(2),nominal_world(1)))';
    delta=nominal_world-x(3:4);
    Nacc=N*rot2d(atan2(delta(2),delta(1)))';
end
A=[A;Nspeed;Nacc];
b=[b;repmat(min(speed,p.v_max)*inset,c.polygon_sides,1); ...
      Nacc*x(3:4)+repmat(p.a_max*tau*inset,c.polygon_sides,1)];
lambda=0;
if startsWith(c.variant,'smooth'),lambda=c.smooth_weight;end
z=(nominal_world+lambda*previous_world)/(1+lambda);
best=Inf;selected=[];
% Explicit zero-translation scan mode. This aligns the existing stopped
% operation convention, not a full-space observability claim. A nonzero
% requested translation can never enter this branch.
if (endsWith(c.variant,'_stop') || aligned) && speed<1e-10 && ...
        norm(ground_velocity)<=p.safety.stop_speed && all(b>=-tol)
    selected=[0;0];info.stationary_mode=true;
end
for i=1:4
    if ~isempty(selected) && info.stationary_mode,break;end
    n=axes(i,:);q=[-n(2),n(1)];
    coverage_half=half;
    if endsWith(c.variant,'_guarded'),coverage_half=max(half-1e-6,0);end
    sector=[q-tan(coverage_half)*n;-q-tan(coverage_half)*n;-n];
    % Both the command and actual predicted ground velocity must remain in
    % this observed cone. Do not convexify the union across blind sectors.
    Ai=[A;sector];bi=[b;zeros(3,1)];
    if enforce_next_cone,Ai=[Ai;beta*sector];bi=[bi;-sector*base];end
    [candidate,ok,cost]=project_polytope_2d(z,Ai,bi,tol);
    if ok && cost<best
        best=cost;selected=candidate;
        if cost<tol^2,break;end
    end
end
if isempty(selected)
    info.feasible=false;info.reason='cbf_infeasible';return
end
u=rot2d(psi)'*selected;info.active=norm(u-nominal)>1e-8;
info.scale=norm(u)/max(speed,eps);if speed<eps,info.scale=1;end
next_v=base+beta*selected;
for i=1:4
    info.next_h(i)=gap(i)-(T+p.dt)*max(supports{i}*next_v);
    info.residual(i)=info.next_h(i)-(1-gamma)*info.h(i);
end
if any(info.residual<-10*tol) || norm(selected)>p.v_max+1e-8 || ...
        norm(selected-x(3:4))>p.a_max*tau+1e-8
    info.feasible=false;info.reason='cbf_numerical_failure';u=nominal;
end
end
