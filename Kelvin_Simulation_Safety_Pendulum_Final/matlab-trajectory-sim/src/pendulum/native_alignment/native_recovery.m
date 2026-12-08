function varargout=native_recovery(operation,varargin)
% Port of sim/hardware_alignment/recovery.py; checked against exported fixtures.
s=[];u=[];rescan=false;
switch operation
case 'init'
 c=varargin{1};s=struct('config',c,'state','RUN','reason','','cycles',0,'scan_requests',0, ...
  'started',NaN,'stopped_since',NaN,'anchor',[],'maximum_observed_retreat',0, ...
  'events',struct('t',{},'state',{},'reason',{}));varargout={s};return;
case 'paused'
 varargout={paused(varargin{1})};return;
case 'trigger'
 s=varargin{1};now=varargin{2};active=varargin{3};triggered=false;
 if active==2 && ~paused(s)
  triggered=true;s.cycles=s.cycles+1;s.started=now;s.stopped_since=NaN;s.anchor=[];
  if s.cycles>s.config.maximum_cycles,s=transition(s,now,'FAILED','cycle_limit');
  else,s=transition(s,now,'BRAKE','native_v5_stop');end
 end
 varargout={s,triggered};return;
case 'filter'
 s=varargin{1};u=varargin{2}(:);if strcmp(s.state,'RECOVER') && norm(u)>s.config.recovery_speed_cap_m_s
  u=u*s.config.recovery_speed_cap_m_s/norm(u);end
 varargout={u};return;
case 'update'
 s=varargin{1};now=varargin{2};pos=varargin{3}(:);v=varargin{4}(:);r=varargin{5};seq=varargin{6};age=varargin{7};c=s.config;
 if ~paused(s),varargout={s,[],false};return;end
 u=zeros(2,1);
 if strcmp(s.state,'FAILED'),varargout={s,u,false};return;end
 if seq==0 || ~isfinite(age) || age>c.maximum_age_s,s=transition(s,now,'FAILED','stale_ranger');
 elseif now-s.started>c.maximum_phase_s,s=transition(s,now,'FAILED','recovery_timeout');
 elseif isnan(r(1)),s=transition(s,now,'FAILED','unknown_front');
 else
  if ~isempty(s.anchor)
   distance=norm(pos-s.anchor);s.maximum_observed_retreat=max(s.maximum_observed_retreat,distance);
   if distance>c.maximum_retreat_m,s=transition(s,now,'FAILED','retreat_distance_limit');end
  end
  if strcmp(s.state,'BRAKE')
   [s,stopped]=confirmed(s,now,v);
   if stopped
    s.stopped_since=NaN;
    if r(1)>=c.scan_front_range_m,s=transition(s,now,'BACKOFF_STOP','already_clear');
    elseif isnan(r(3)) || r(3)<c.minimum_back_range_m,s=transition(s,now,'FAILED','back_not_clear');
    else,s.anchor=pos;s=transition(s,now,'BACKOFF','restore_scan_clearance');end
   end
  elseif strcmp(s.state,'BACKOFF')
   if r(1)>=c.scan_front_range_m,s.stopped_since=NaN;s=transition(s,now,'BACKOFF_STOP','scan_clearance_reached');
   elseif isnan(r(3)) || r(3)<c.minimum_back_range_m,s=transition(s,now,'FAILED','back_not_clear');
   else,u=[-c.retreat_speed_m_s;0];end
  elseif strcmp(s.state,'BACKOFF_STOP')
   if r(1)<c.scan_front_range_m-.03,s=transition(s,now,'FAILED','clearance_lost');
   else
    [s,stopped]=confirmed(s,now,v);
    if stopped,s.scan_requests=s.scan_requests+1;s=transition(s,now,'RECOVER','original_scan_requested');rescan=true;end
   end
  end
 end
 varargout={s,u,rescan};return;
otherwise,error('Unknown native recovery operation');
end
end
function tf=paused(s),tf=ismember(s.state,{'BRAKE','BACKOFF','BACKOFF_STOP','FAILED'});end
function s=transition(s,t,state,reason)
s.state=state;s.reason=reason;s.events(end+1)=struct('t',t,'state',state,'reason',reason);
end
function [s,tf]=confirmed(s,t,v)
tf=false;
if norm(v)<s.config.stop_speed_m_s
 if isnan(s.stopped_since),s.stopped_since=t;end
 tf=t-s.stopped_since>=s.config.stop_dwell_s-1e-8;
else,s.stopped_since=NaN;end
end
