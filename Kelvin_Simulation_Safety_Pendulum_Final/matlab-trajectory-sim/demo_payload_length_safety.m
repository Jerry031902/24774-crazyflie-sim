function report=demo_payload_length_safety(output_dir,calibration_dir)
% Declared identification -> held-out checks -> matched length-aware missions.
root=fileparts(mfilename('fullpath'));addpath(root);setup_paths();info=build_native_pendulum();
assert(~isfolder(output_dir),'Use a new output folder');mkdir(output_dir);
p=default_params();p.map.xlim=[0 12];p.map.ylim=[0 8];empty=make_environment(p,{});
table=struct('version','length-envelope-v1','load_mass_kg',.005,'body_mass_kg',.03, ...
 'anchor_body_m',[0;0;-.015],'fit_speeds_m_s',[.3 .75 1],'held_out_speeds_m_s',[.5 .9], ...
 'gain_factor',1.2,'distance_margin_m',.01,'max_speed_m_s',1,'records',struct([]));
write_json(fullfile(output_dir,'DECLARED_PLAN.json'),struct('lengths_m',[.1 .2 .25],'model',table, ...
 'conditions',{{'clear','fixed_box','late_popup'}},'modes',{{'off','v5_recovery','payload_recovery'}}, ...
 'speed_m_s',1,'height_m',.3,'popup_s',3.02,'popup_gap_m',.5, ...
 'scope','No angle/map input to guard. Nominal deterministic calibration; no statistical or robust safety claim.'));
lengths=[.1 .2 .25];records=struct([]);
if nargin<2,calibration_dir='';end
if ~isempty(calibration_dir)
 table=jsondecode(fileread(fullfile(calibration_dir,'CALIBRATION.json')));
 assert(isequal(table.fit_speeds_m_s(:)',[.3 .75 1]) && isequal(table.held_out_speeds_m_s(:)',[.5 .9]));
 write_json(fullfile(output_dir,'CALIBRATION_REUSE.json'),struct('source',calibration_dir, ...
  'reason','Only navigation sweep configuration changed; empty-braking plant/PID/initial conditions unchanged. Raw identification data remain in the source directory.'));
end
for ell=lengths
 if ~isempty(table.records) && any(abs([table.records.length_m]-ell)<1e-10),continue;end
 h=native_pendulum_params(info.manifest);h.length=ell;h.load_mass=.005;h.height=.3;
 folder=fullfile(output_dir,sprintf('length_%03dmm',round(1000*ell)));mkdir(folder);
 observed=struct([]);
 for speed=[table.fit_speeds_m_s(:)' table.held_out_speeds_m_s(:)']
  c=struct('mode','off','speed',speed,'follow_speed',.1,'experiment','braking', ...
   'cruise_s',3.02,'observe_s',4,'initial_forward_speed',speed);
  name=sprintf('braking_v%03d',round(100*speed));
  fprintf('LENGTH_IDENTIFY L=%.2f speed=%.2f\n',ell,speed);
  L=run_native_pendulum_simulation([3 4],[9 4],empty,h,c,info);save_case(L,folder,name);
  ix=find(abs(L.t-3.02)<1e-8,1);assert(~isempty(ix));after=L.t>=3.02-1e-9;
  d=max(L.state(after,1)-L.state(ix,1));v=L.state(ix,4);
  valid=strcmp(L.metrics.status,'observation_complete') && ~L.metrics.collision && ...
   L.metrics.minimum_tension_N>0 && L.metrics.min_payload_floor_m>0 && L.metrics.final_body_speed_m_s<.05;
  r=struct('command_speed_m_s',speed,'initial_speed_m_s',v,'body_peak_m',d,'usable',valid, ...
   'split','fit','metrics',L.metrics);
  if ismember(speed,table.held_out_speeds_m_s),r.split='held_out';end
  if isempty(observed),observed=r;else,observed(end+1)=r;end %#ok<AGROW>
 end
 fit=strcmp({observed.split},'fit');gain=table.gain_factor*max([observed(fit).body_peak_m]./[observed(fit).initial_speed_m_s]);
 held=observed(~fit);pred=gain*[held.initial_speed_m_s]+table.distance_margin_m*min([held.initial_speed_m_s]/.03,1);
 entry=struct('length_m',ell,'gain_s',gain,'calibration_passed',all([observed(fit).usable]), ...
  'validation_passed',all([held.usable]) && all([held.body_peak_m]<=pred+1e-10), ...
  'held_out_prediction_m',pred,'observations',observed);
 if isempty(table.records),table.records=entry;else,table.records(end+1)=entry;end %#ok<AGROW>
end
write_json(fullfile(output_dir,'CALIBRATION.json'),table);
assert(all([table.records.calibration_passed]) && all([table.records.validation_passed]),'Identification/held-out gate failed; missions skipped');
for ell=lengths
 h=native_pendulum_params(info.manifest);h.length=ell;h.load_mass=.005;h.height=.3;
 folder=fullfile(output_dir,sprintf('length_%03dmm',round(1000*ell)));if ~isfolder(folder),mkdir(folder);end
 s=payload_length_safety('init',h,table);
 write_json(fullfile(folder,'DESIGN.json'),struct('guard',s,'demands_at_speeds',[.1 .3 .5 .75 1], ...
  'required_m',arrayfun(@(v)payload_length_safety('distance',s,v),[.1 .3 .5 .75 1]), ...
  'recovery',payload_length_safety('recovery',s,info.manifest.recovery)));
 for scenario={'clear','fixed_box','late_popup'}
  label=scenario{1};env=empty;tmax=120;speed=1;
  if strcmp(label,'clear'),tmax=1;speed=.3;
  elseif strcmp(label,'fixed_box'),env=make_environment(p,{obstacle_square([6.9 4],.6)});
  else,env.scheduled=struct('time',3.02,'obstacle',obstacle_square([6.89 4],.6));end
  rc=payload_length_safety('recovery',s,info.manifest.recovery);
  sweep=.3; % Original navigator unchanged; avoid confounding with a new sweep.
  modes={'off','v5_recovery','payload_recovery'};logs=cell(1,3);
  for j=1:3
   c=struct('mode',modes{j},'speed',speed,'follow_speed',.1,'t_max',tmax,'stop_at_arrival',true, ...
    'initial_forward_speed',speed,'payload_safety_table',table,'sweep',sweep);
   name=[label '_' modes{j}];fprintf('LENGTH_MISSION L=%.2f case=%s\n',ell,name);
   L=run_native_pendulum_simulation([3 4],[9 4],env,h,c,info);logs{j}=L;save_case(L,folder,name);
   first=NaN;range=NaN;
   if ~isempty(L.recovery.events),first=L.recovery.events(1).t;[~,ii]=min(abs(L.t-first));range=L.raw_mm(ii,1)/1000;end
   r=struct('length_m',ell,'scenario',label,'mode',modes{j},'metrics',L.metrics, ...
    'first_intervention_s',first,'front_at_intervention_m',range, ...
    'radius_m',s.radius_m,'required_at_1m_s',payload_length_safety('distance',s,1), ...
    'navigation_sweep_m',sweep,'recovery',L.recovery,'file',[sprintf('length_%03dmm/',round(1000*ell)) name '.csv']);
   if isempty(records),records=r;else,records(end+1)=r;end %#ok<AGROW>
   fprintf('  %s collision=%d load_gap=%.5f t=%.3f\n',L.metrics.status,L.metrics.collision,L.metrics.min_load_obstacle_gap_m,L.metrics.observation_end_s);
  end
  if strcmp(label,'clear')
   assert(isequal(logs{1}.command,logs{2}.command) && isequal(logs{1}.command,logs{3}.command),'Clear-path commands changed');
   assert(max(abs(logs{1}.state-logs{3}.state),[],'all')<1e-10,'Clear-path state changed');
  elseif strcmp(label,'late_popup')
   assert(isequal(logs{1}.pre_event_physics,logs{2}.pre_event_physics) && ...
    isequal(logs{1}.pre_event_physics,logs{3}.pre_event_physics),'Pre-popup physics differs');
  end
 end
end
report=struct('calibration',table,'cases',records,'alignment',info,'hardware_changed',false, ...
 'scope','MATLAB coupled model, truth body feedback; length-only full-reach envelope. Not PhysX or payload hardware validation.');
write_json(fullfile(output_dir,'SUMMARY.json'),report);
repo=fileparts(root);
for r=info.source_sha256
 relative=r.path(numel(repo)+2:end);target=fullfile(output_dir,'source_snapshot',relative);
 if ~isfolder(fileparts(target)),mkdir(fileparts(target));end;copyfile(r.path,target);
end
copyfile([mfilename('fullpath') '.m'],fullfile(output_dir,'source_snapshot','demo_payload_length_safety.m'));
copyfile(fullfile(root,'PAYLOAD_LENGTH_SAFETY_PROTOCOL.md'),output_dir);
fprintf('PAYLOAD_LENGTH_COMPLETE=%s\n',output_dir);
end
function save_case(L,folder,name)
save(fullfile(folder,[name '.mat']),'L');write_native_pendulum_trace(L,fullfile(folder,[name '.csv']));
end
function write_json(path,value)
fid=fopen(path,'w');assert(fid>=0);fprintf(fid,'%s\n',jsonencode(value,'PrettyPrint',true));fclose(fid);
end
