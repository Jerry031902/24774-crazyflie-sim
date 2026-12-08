function varargout=payload_length_safety(operation,varargin)
% Length-aware forward stopping guard; no payload truth/map input at runtime.
% Calibration is nominal coupled-model identification, not a safety certificate.
switch operation
case 'nominal'
 v=max(0,varargin{1});d=.3368956679*v+.01*min(v/.03,1);
 if v>1.006252289,d=max(d,v*v);end
 varargout={d};
case 'radius'
 h=varargin{1};
 if h.load_mass==0,R=.055;
 else,R=max(hypot(h.body_radius,h.body_half_height),norm(h.anchor_body)+h.length+max(h.load_radius,h.cable_radius));end
 varargout={R};
case 'init'
 h=varargin{1};table=varargin{2};
 assert(abs(h.load_mass-table.load_mass_kg)<1e-12,'Payload mass outside identified model');
 ix=find(abs([table.records.length_m]-h.length)<1e-10,1);assert(~isempty(ix),'payloadLength:uncalibrated','Uncalibrated cable length');r=table.records(ix);
 assert(r.calibration_passed && r.validation_passed,'Calibration/held-out validation failed');
 assert(abs(h.mass-table.body_mass_kg)<1e-12 && norm(h.anchor_body-table.anchor_body_m(:))<1e-12);
 s=struct('version','length-envelope-v3','length_m',h.length,'load_mass_kg',h.load_mass, ...
  'radius_m',payload_length_safety('radius',h),'gain_s',r.gain_s,'distance_margin_m',table.distance_margin_m, ...
  'max_speed_m_s',table.max_speed_m_s,'position_reserve_m',.25,'minimum_payload_clearance_m',.05,'range_error_m',.03,'delay_s',.35, ...
  'events',struct('t',{},'range_m',{},'velocity_m_s',{},'required_m',{}),'interventions',0);
 varargout={s};
case 'distance'
 s=varargin{1};v=max(0,varargin{2});
 assert(isfinite(v) && v<=s.max_speed_m_s+1e-5,'Speed outside length-model calibration domain');
 loaded=s.gain_s*v+s.distance_margin_m*min(v/.03,1);
 body=max(payload_length_safety('nominal',v),loaded);
 extent=max(s.position_reserve_m+.055,s.radius_m+s.minimum_payload_clearance_m);
 varargout={s.range_error_m+extent+s.delay_s*v+body};
case 'recovery'
 s=varargin{1};c=varargin{2};
 v=c.recovery_speed_cap_m_s;
 legacy=.335+.35*v+payload_length_safety('nominal',v);
 target=c.scan_front_range_m+max(0,payload_length_safety('distance',s,v)-legacy);
 extra=target-c.scan_front_range_m;
 c.scan_front_range_m=target;c.maximum_retreat_m=c.maximum_retreat_m+extra;
 c.maximum_phase_s=c.maximum_phase_s+extra/c.retreat_speed_m_s;
 c.minimum_back_range_m=max(c.minimum_back_range_m,payload_length_safety('distance',s,c.retreat_speed_m_s));
 varargout={c};
case 'check'
 s=varargin{1};now=varargin{2};range=varargin{3};v=varargin{4};requested=varargin{5};
 demand=payload_length_safety('distance',s,v);
 stop=requested>0 && ~(isinf(range)&&range>0) && (isnan(range)||range<=demand);
 if stop
  s.interventions=s.interventions+1;s.events(end+1)=struct('t',now,'range_m',range,'velocity_m_s',v,'required_m',demand);
 end
 varargout={s,stop,demand};
otherwise,error('Unknown payload length safety operation');
end
end
