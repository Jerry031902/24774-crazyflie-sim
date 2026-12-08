function log=run_native_pendulum_simulation(start,goal,env,h,c,info)
% Native C WedgeBug/v5 + matched recovery + stock 47-17 PID -> coupled plant.
% Navigation-phase warm-start model. Not PhysX/stock EKF/hardware validation.
if nargin<6,info=build_native_pendulum();end
if nargin<5,c=struct();end
c=defaults(c);M=info.manifest;pid=info.pid.mex_name;dt=h.physics_dt;ratio=round(.02/dt);
assert(abs(dt-.001)<1e-12 && h.load_mass>=0 && h.mass>0);
assert(ismember(c.mode,{'off','v5','v5_recovery','payload_recovery'}));assert(ismember(c.experiment,{'navigation','hover','braking'}));
assert(.05<=c.speed && c.speed<=1. && c.follow_speed<=c.speed);
assert(isfinite(c.initial_forward_speed) && c.initial_forward_speed>=0 && c.initial_forward_speed<=1);
y=pendulum_initial_state(start,0,h);y(4)=c.initial_forward_speed;
y(1)=y(1)-c.initial_forward_speed*h.warmup_s;feval(pid,'reset');
warm_target=[c.initial_forward_speed;0;h.height;0;0];
if h.trim_hover,feval(pid,'trim',y(1:13),warm_target,(h.mass+h.load_mass)*h.gravity);end
pending=struct('raw',{},'sample_tick',{},'delivery_tick',{},'seq',{});sequence=0;
live=struct('raw',nan(4,1),'sample_tick',0,'delivery_tick',0,'seq',0);
warm_n=round(h.warmup_s/dt);warm_min=y(3);
for tick=0:warm_n-1
 world=environment_at(env,(tick-warm_n)*dt);
 [live,pending,sequence]=sensor(y,tick,world,h,M,live,pending,sequence);
 wrench=feval(pid,'step',y(1:13),warm_target);[y,d]=pendulum_step(y,wrench,h);warm_min=min(warm_min,y(3));
 if h.load_mass>0 && d.minimum_stage_tension<=0,error('nativePendulum:warmup','Taut-cable domain lost during warmup');end
end
native_v5_mex('init',[~strcmp(c.mode,'off');0;c.speed;c.follow_speed;c.sweep;start(:);goal(:)]);
extended=ismember(c.mode,{'v5_recovery','payload_recovery'});payload=[];recovery_config=M.recovery;
if strcmp(c.mode,'payload_recovery')
 payload=payload_length_safety('init',h,c.payload_safety_table);
 recovery_config=payload_length_safety('recovery',payload,recovery_config);
end
safe=native_recovery('init',recovery_config);f=zeros(19,1);u=zeros(2,1);yawrate=0;phase='navigate';
if ~strcmp(c.experiment,'navigation'),phase=c.experiment;end
N=ceil(c.t_max/.02)+4;Y=zeros(N,19);U=zeros(N,3);T=zeros(N,1);D=zeros(N,19);G=zeros(N,3);F=zeros(N,10);RAW=zeros(N,4);
STATE=cell(N,1);PHASE=cell(N,1);age_log=zeros(N,1);PDEMAND=nan(N,1);payload_demand=NaN;n=0;status='timeout';collided=false;arrived=false;arrive_at=NaN;
O=zeros(N,3);minimum_obstacle=[Inf Inf Inf];collision_component='';
hold_at=NaN;hold_xy=[];hold_yaw=0;minimum=[Inf Inf Inf];max_swing=0;max_tilt=0;min_tension=Inf;projection=zeros(1,3);
min_floor=Inf;physics_count=0;saturated=0;wrench=zeros(10,1);
prefix_end=0;
if isfield(env,'scheduled') && ~isempty(env.scheduled),prefix_end=min([env.scheduled.time]);end
prefix=zeros(max(0,ceil(prefix_end/dt)),35);prefix_n=0;
if ~strcmp(c.experiment,'navigation'),c.t_max=c.cruise_s+c.observe_s;if strcmp(c.experiment,'hover'),c.t_max=c.observe_s;end;end
last=0;
for step=0:round(c.t_max/dt)
 now=step*dt;world=environment_at(env,now);
 [live,pending,sequence]=sensor(y,step+warm_n,world,h,M,live,pending,sequence);
 [observed,~]=pendulum_observation(y,now,h);k=pendulum_kinematics(y,h);ko=pendulum_kinematics(observed,h);
 clear=native_pendulum_clearance(y,world,h);minimum=min(minimum,[clear.body,clear.load,clear.cable]);
 obstacle_gap=[clear.body_obstacle,clear.load_obstacle,clear.cable_obstacle];minimum_obstacle=min(minimum_obstacle,obstacle_gap);
 min_floor=min(min_floor,clear.floor_load);max_tilt=max(max_tilt,k.tilt_deg);
 if h.load_mass>0,max_swing=max(max_swing,k.swing_deg);end
 age=(step+warm_n-live.delivery_tick)*dt;
 if mod(step,ratio)==0
  if strcmp(c.experiment,'navigation') && strcmp(phase,'navigate')
   paused=extended && native_recovery('paused',safe);override=[];
   if paused
    ranges=decode(live.raw);[safe,override,rescan]=native_recovery('update',safe,now,observed(1:2),observed(4:5),ranges,live.seq,age);
    if rescan,native_v5_mex('scan',[observed(1:2);ko.yaw;now]);end
    if strcmp(safe.state,'FAILED'),phase='recovery_failed';end
   else
    f=native_v5_mex('step',now,[observed(1:2);observed(4:5);ko.yaw],live.raw,live.seq,(live.delivery_tick-warm_n)*dt,0);
    if extended
     active=f(9);payload_stop=false;
     if ~isempty(payload)
      forward=ko.rotation(:,1)'*observed(4:6);ranges=decode(live.raw);
      payload_demand=payload_length_safety('distance',payload,forward);
      if active~=2 && live.seq>0 && age<=M.recovery.maximum_age_s
       [payload,payload_stop,payload_demand]=payload_length_safety('check',payload,now,ranges(1),forward,f(4));
       if payload_stop,active=2;end
      end
     end
     [safe,triggered]=native_recovery('trigger',safe,now,active);
     if triggered
      override=zeros(2,1);
      if payload_stop && strcmp(safe.state,'BRAKE'),safe.reason='payload_length_stop';safe.events(end).reason=safe.reason;end
     end
    end
   end
   u=f(1:2);if norm(u)>1,u=u/norm(u);end
   if extended,u=native_recovery('filter',safe,u);end
   yawrate=max(-pi,min(pi,f(3)));if ~isempty(override),u=override;yawrate=0;end
   if ~paused && f(16)>0,phase='landing_requested';
   elseif ~paused && f(7)==3
    arrived=f(17)==1 && f(18)==0;arrive_at=now;
    if arrived,phase='arrive';else,phase='unreachable';end
   end
  elseif strcmp(c.experiment,'braking')
   u=[c.speed*(now<c.cruise_s-1e-9);0];yawrate=0;
  elseif strcmp(c.experiment,'hover'),u=zeros(2,1);yawrate=0;
  elseif strcmp(phase,'arrive')
   u=zeros(2,1);yawrate=0;
   if norm(observed(4:5))<.05 || now-arrive_at>3,hold_xy=observed(1:2);hold_yaw=ko.yaw;hold_at=now;phase='hold';end
  end
  n=n+1;T(n)=now;Y(n,:)=y';U(n,:)=[u' yawrate];D(n,:)=f';G(n,:)=[clear.body clear.load clear.cable];F(n,:)=wrench';RAW(n,:)=live.raw';
  STATE{n}=safe.state;PHASE{n}=phase;age_log(n)=age;last=now;
  O(n,:)=obstacle_gap;PDEMAND(n)=payload_demand;
 end
 if clear.minimum<=0
  status='collision';collided=true;
  labels={'body','load','cable'};[~,index]=min([clear.body clear.load clear.cable]);collision_component=labels{index};break;
 elseif k.tilt_deg>h.max_tilt_deg || (h.load_mass>0 && k.swing_deg>h.max_swing_deg),status='model_domain_exceeded';break;
 elseif ismember(phase,{'unreachable','landing_requested','recovery_failed'}),status=phase;break;
 elseif c.stop_at_arrival && arrived,status='goal_reached';break;
 elseif ~isnan(hold_at) && now-hold_at>=h.post_goal_s-1e-9,status='goal_observation_complete';break;
 elseif step==round(c.t_max/dt),if ~strcmp(c.experiment,'navigation'),status='observation_complete';end;break;
 end
 if strcmp(phase,'hold'),target=[hold_xy;h.height;hold_yaw;2];else,target=[u;h.height;yawrate;0];end
 wrench=feval(pid,'step',observed(1:13),target);
 if now<prefix_end-1e-10
  prefix_n=prefix_n+1;prefix(prefix_n,:)=[now,y',target',wrench'];
 end
 [yn,d]=pendulum_step(y,wrench,h);
 if h.load_mass>0,min_tension=min(min_tension,d.minimum_stage_tension);end
 projection=max(projection,[d.raw_length_error,d.raw_tangent_error,d.raw_quaternion_error]);
 physics_count=physics_count+1;saturated=saturated+wrench(9);
 if any(~isfinite(yn)) || (h.load_mass>0 && d.minimum_stage_tension<=0),status='taut_cable_domain_exceeded';break;end
 y=yn;
end
if now>last+1e-10
 n=n+1;T(n)=now;Y(n,:)=y';U(n,:)=[u' yawrate];D(n,:)=f';G(n,:)=[clear.body clear.load clear.cable];F(n,:)=wrench';RAW(n,:)=live.raw';STATE{n}=safe.state;PHASE{n}=phase;age_log(n)=age;
 O(n,:)=obstacle_gap;PDEMAND(n)=payload_demand;
end
k=pendulum_kinematics(y,h);if h.load_mass==0,min_tension=NaN;max_swing=NaN;min_floor=NaN;end
log=struct('t',T(1:n),'state',Y(1:n,:),'command',U(1:n,:),'native',D(1:n,:),'clearance',G(1:n,:), ...
 'wrench',F(1:n,:),'raw_mm',RAW(1:n,:),'range_age_s',age_log(1:n),'recovery_state',{STATE(1:n)},'phase',{PHASE(1:n)}, ...
 'params',h,'config',c,'control_alignment',info,'recovery',safe,'start',start(:)','goal',goal(:)','environment',env);
log.obstacle_clearance=O(1:n,:);
log.payload_safety=payload;log.payload_required_distance_m=PDEMAND(1:n);
log.pre_event_physics=prefix(1:prefix_n,:);
log.metrics=struct('status',status,'arrived',arrived,'collision',collided,'arrival_s',arrive_at, ...
 'observation_end_s',now,'goal_error_m',norm(y(1:2)-goal(:)),'min_body_gap_m',minimum(1), ...
 'min_load_gap_m',minimum(2),'min_cable_gap_m',minimum(3),'max_swing_deg',max_swing,'max_tilt_deg',max_tilt, ...
 'minimum_tension_N',min_tension,'min_payload_floor_m',min_floor,'warmup_min_height_m',warm_min, ...
 'final_body_speed_m_s',norm(y(4:6)),'max_projection_error',projection,'saturation_fraction',saturated/max(1,physics_count), ...
 'interventions',f(11),'scan_requests',f(12),'recovery_cycles',safe.cycles);
log.metrics.min_body_obstacle_gap_m=minimum_obstacle(1);log.metrics.min_load_obstacle_gap_m=minimum_obstacle(2);
log.metrics.min_cable_obstacle_gap_m=minimum_obstacle(3);log.metrics.collision_component=collision_component;
log.metrics.payload_interventions=0;if ~isempty(payload),log.metrics.payload_interventions=payload.interventions;end
log.metrics.total_interventions=f(11)+log.metrics.payload_interventions;
log.scope='Same native C navigation/v5, matched recovery, 47-17 PID/profile; MATLAB coupled plant and declared truth feedback, not PhysX or stock EKF.';
end
function c=defaults(c)
f=struct('mode','v5_recovery','speed',.1,'follow_speed',.1,'sweep',.3,'experiment','navigation','t_max',90,'cruise_s',3,'observe_s',4,'stop_at_arrival',false,'initial_forward_speed',0);
names=fieldnames(f);for i=1:numel(names),if ~isfield(c,names{i}),c.(names{i})=f.(names{i});end;end
end
function [live,pending,sequence]=sensor(y,tick,env,h,M,live,pending,sequence)
period=round(M.model.ranger_period_s/.001);delay=round(M.model.ranger_delay_s/.001);
if mod(tick,period)==0
 sequence=sequence+1;pending(end+1)=struct('raw',native_pendulum_ranger(y,env,h,M),'sample_tick',tick,'delivery_tick',tick+delay,'seq',sequence);
end
while ~isempty(pending) && pending(1).delivery_tick<=tick,live=pending(1);pending(1)=[];end
end
function r=decode(raw)
r=raw/1000;r(raw>=32767 | raw>4000)=Inf;r(raw<0)=NaN;
end
