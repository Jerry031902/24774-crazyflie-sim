function L=cbf_wall_bench(p,nominal)
%CBF_WALL_BENCH E2: fixed intent, real sensor queue, retained monitor/arbiter.
% No WedgeBug route transitions. A wall cannot be passed in this benchmark;
% tangent progress and stopping are mechanisms, not mission completion.
env=make_environment(p,{obstacle_rect([5 4],[.12 7.8])});
x=[3;4;0;0];psi=0;s=safety_init(x,0);history=[];
frame=ranger_frame(inf(4,1),NaN,NaN,x(1:2),psi,0);
pending=struct('frame',{});seq=0;next_read=0;rng(p.seed);
duration=8;
if isfield(p,'bench')
    duration=p.bench.duration;
    x=[4.94-p.radius-p.bench.clearance;4;p.bench.speed;0];
    s=safety_init(x,0);s.state='NORMAL';
    % One fresh initial observation shared by all methods, followed by the
    % normal delayed queue. Avoid confusing startup HOLD with reactive braking.
    frame=ranger_frame(read_rangers(x(1:2),psi,env,p),0,0,x(1:2),psi,1);
    seq=1;next_read=p.ranger.period;
end
N=round(duration/p.dt)+1;t=(0:N-1)'*p.dt;
X=zeros(N,4);U=zeros(N,2);SS=zeros(N,1);accepted=false(N,1);
checked=accepted;active=accepted;stationary=accepted;feasible=true(N,1);look=false(N,4);
H=nan(N,4);residual=H;T=nan(N,1);gamma=T;cpu=zeros(N,1);
samplepos=nan(N,2);sampleyaw=zeros(N,1);processed=inf(N,4);GV=zeros(N,2);
gap=zeros(N,1);reason=repmat({''},N,1);previous=[0;0];
for k=1:N
    now=t(k);
    if now>=next_read-1e-9
        seq=seq+1;
        f=ranger_frame(read_rangers(x(1:2),psi,env,p),now,now+p.ranger.latency,x(1:2),psi,seq);
        pending(end+1).frame=f;next_read=next_read+p.ranger.period; %#ok<AGROW>
    end
    while ~isempty(pending) && pending(1).frame.delivery_time<=now+1e-9
        frame=pending(1).frame;pending(1)=[];
    end
    velocity=x(3:4);
    [data,history]=range_processing(frame,history,now,p);
    running=ismember(s.state,{'NORMAL','RECOVER'});candidate=[0;0];
    if running,candidate=nominal;s.navigator_time=now;s.last_nominal=nominal;end
    if strcmp(s.state,'RECOVER')
        f=min(max((now-s.recover_since)/p.safety.recover_time,0),1);
        candidate=sat_norm(candidate,p.safety.recover_speed+f*(p.nav.v_cruise-p.safety.recover_speed));
    end
    d=struct('checked',false,'active',false,'feasible',true,'h',nan(4,1), ...
        'residual',nan(4,1),'look',false(4,1),'T',NaN,'gamma',NaN,'solve_time_s',0,'stationary_mode',false);
    if running && strcmp(p.safety.method,'cbf')
        [candidate,d]=cbf_filter(data,x,psi,candidate,velocity,now,p,previous);
    end
    primary=primary_monitor(data,x,psi,candidate,0,velocity,now,p);
    if ~d.feasible,primary.trip=true;primary.reason=d.reason;end
    s.primary_time=now;
    health=struct('primary_time',now,'navigator_time',s.navigator_time,'navigator_required',running, ...
        'last_seq',s.raw_seq,'last_sample_time',s.raw_sample_time);
    backup=backup_monitor(frame,x,psi,velocity,now,health,p);
    if frame.seq>s.raw_seq,s.raw_seq=frame.seq;s.raw_sample_time=frame.sample_time;end
    [s,accept,~]=command_arbiter(s,primary,backup,x,velocity,now,frame.seq,p);
    if accept,u=candidate;else,[u,~]=fallback_step(s,x,psi,velocity,p);end
    if ~p.safety.enabled
        u=nominal;accept=true;
    end
    previous=u;
    X(k,:)=x';U(k,:)=u';SS(k)=find(strcmp(s.state,{'NORMAL','BRAKE','HOLD','RECOVER'}));
    if ~p.safety.enabled,SS(k)=0;end
    accepted(k)=accept;checked(k)=d.checked;active(k)=d.active;feasible(k)=d.feasible;
    stationary(k)=d.stationary_mode;
    H(k,:)=d.h';residual(k,:)=d.residual';look(k,:)=d.look';
    T(k)=d.T;gamma(k)=d.gamma;cpu(k)=d.solve_time_s;
    samplepos(k,:)=frame.pos';sampleyaw(k)=frame.psi;processed(k,:)=data.ranges';
    GV(k,:)=velocity';gap(k)=obstacle_distance(env,x(1:2)')-p.radius;reason{k}=s.reason;
    if gap(k)<0 || k==N,break;end
    [x,psi]=dynamics_step(x,psi,u,0,[0;0],p);
end
L=struct('t',t(1:k),'x',X(1:k,:),'u_body',U(1:k,:),'psi',zeros(k,1), ...
    'ground_velocity',GV(1:k,:),'safety_state',SS(1:k),'safety_events',s.events, ...
    'safety_reason',{reason(1:k)},'command_accepted',accepted(1:k),'cbf_checked',checked(1:k), ...
    'cbf_active',active(1:k),'cbf_feasible',feasible(1:k),'cbf_h',H(1:k,:), ...
    'cbf_stationary_mode',stationary(1:k), ...
    'cbf_residual',residual(1:k,:),'cbf_look',look(1:k,:),'cbf_T',T(1:k),'cbf_gamma',gamma(1:k), ...
    'cbf_solve_time_s',cpu(1:k),'ranger_sample_pos',samplepos(1:k,:), ...
    'ranger_sample_yaw',sampleyaw(1:k),'processed_ranges',processed(1:k,:), ...
    'gap',gap(1:k),'collided',any(gap(1:k)<0),'safety_last_error','');
if ~p.safety.enabled,L.safety_events=s.events([]);end
end
