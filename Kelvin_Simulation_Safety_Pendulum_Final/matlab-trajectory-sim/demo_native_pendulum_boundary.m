function report=demo_native_pendulum_boundary(output_dir,speed,gaps,initial_speed,calibration_file)
% Bounded simulation search. No changes to v5, PID, recovery or payload model.
root=fileparts(mfilename('fullpath'));addpath(root);setup_paths();info=build_native_pendulum();
if nargin<3,gaps=[];end
if nargin<4,initial_speed=0;end
if nargin<5,calibration_file='';end
assert(isscalar(speed) && speed>=.1 && speed<=1);
assert(~isfolder(output_dir),'Use a new output directory');mkdir(output_dir);
p=default_params();p.map.xlim=[0 12];p.map.ylim=[0 8];empty=make_environment(p,{});
base=struct('start',[3 4],'goal',[9 4],'appearance_s',3.02,'speed_m_s',speed, ...
 'follow_speed_m_s',.1,'height_m',.3,'dSweep_m',.3,'load_mass_kg',.005,'cable_length_m',.2, ...
 'box_size',[.6 .6 .6],'timeout_s',120,'feedback','truth','stop_at_arrival',true,'initial_forward_speed_m_s',initial_speed, ...
 'calibration_reused_from',calibration_file, ...
 'gap_rule','Default: round([nominal_budget-.02, nominal_budget+.04, nominal_budget+.10], .01m); nominal_budget = zero-reference peak occupied forward extent + event speed*0.18s. This is an exploratory scale, not a certified bound.');
write_json(fullfile(output_dir,'protocol_before_calibration.json'),base);
h=native_pendulum_params(info.manifest);h.length=.2;h.load_mass=.005;h.height=.3;
c=struct('mode','off','speed',speed,'follow_speed',.1,'experiment','braking', ...
 'cruise_s',3.02,'observe_s',4,'t_max',120,'stop_at_arrival',true,'initial_forward_speed',initial_speed);
if isempty(calibration_file)
 fprintf('BOUNDARY_CALIBRATION speed=%.2f\n',speed);
 A=run_native_pendulum_simulation(base.start,base.goal,empty,h,c,info);A.name='empty_braking';
else
 fprintf('BOUNDARY_CALIBRATION_REUSE=%s\n',calibration_file);S=load(calibration_file,'L');A=S.L;
 assert(isequal(A.params,h) && A.config.speed==speed && A.config.initial_forward_speed==initial_speed);
 assert(isequal(A.control_alignment.source_sha256,info.source_sha256),'Calibration source mismatch');
end
save_case(A,output_dir,'empty_braking');
[~,event_i]=min(abs(A.t-base.appearance_s));assert(abs(A.t(event_i)-base.appearance_s)<1e-9);
after=A.t>=base.appearance_s-1e-9;x0=A.state(event_i,1);v0=A.state(event_i,4);
body_peak=max(A.state(after,1)-x0);load_front_peak=-Inf;
for j=find(after)'
 k=pendulum_kinematics(A.state(j,:)',h);load_front_peak=max(load_front_peak,k.load(1)+h.load_radius-(x0+h.body_radius));
end
occupied_peak=max(body_peak,load_front_peak);budget=occupied_peak+max(0,v0)*.18;
calibration=struct('metrics',A.metrics,'event_body_x_m',x0,'event_forward_speed_m_s',v0, ...
 'body_peak_travel_m',body_peak,'load_front_peak_relative_to_initial_body_front_m',load_front_peak, ...
 'nominal_occupied_peak_m',occupied_peak,'nominal_reaction_travel_m',max(0,v0)*.18,'nominal_gap_budget_m',budget);
usable=strcmp(A.metrics.status,'observation_complete') && ~A.metrics.collision && A.metrics.minimum_tension_N>0 && A.metrics.min_payload_floor_m>0;
if isempty(gaps),gaps=unique(max(.10,round(100*(budget+[-.02 .04 .10]))/100));end
assert(all(gaps>0));base.gaps_m=gaps;base.calibration=calibration;base.calibration_usable=usable;
write_json(fullfile(output_dir,'protocol.json'),base);
fprintf('  calibration=%s v=%.4f body travel=%.4f budget=%.4f gaps=%s\n',A.metrics.status,v0,body_peak,budget,mat2str(gaps));
pairs=struct([]);
if usable
 for gap=gaps
  folder=fullfile(output_dir,sprintf('gap_%04dmm',round(gap*1000)));mkdir(folder);
  center=[x0+h.body_radius+gap+.3,4];env=empty;env.scheduled=struct('time',base.appearance_s,'obstacle',obstacle_square(center,.6));
  plan=base;plan.requested_gap_m=gap;plan.box_center=center;plan.box_near_face_x_m=center(1)-.3;
  write_json(fullfile(folder,'protocol.json'),plan);logs=cell(1,2);idx=0;
  for mode={'off','v5_recovery'}
   idx=idx+1;c=struct('mode',mode{1},'speed',speed,'follow_speed',.1,'t_max',120,'stop_at_arrival',true,'initial_forward_speed',initial_speed);
   fprintf('BOUNDARY_CASE speed=%.2f gap=%.3f mode=%s\n',speed,gap,mode{1});
   L=run_native_pendulum_simulation(base.start,base.goal,env,h,c,info);L.name=mode{1};save_case(L,folder,mode{1});logs{idx}=L;
   fprintf('  status=%s collision=%d component=%s body/box=%.5f load/box=%.5f t=%.3f\n', ...
    L.metrics.status,L.metrics.collision,L.metrics.collision_component,L.metrics.min_body_obstacle_gap_m,L.metrics.min_load_obstacle_gap_m,L.metrics.observation_end_s);
  end
  off=logs{1};on=logs{2};prefix=isequal(off.pre_event_physics,on.pre_event_physics) && size(off.pre_event_physics,1)==3020;
  early_off=off.t<base.appearance_s;early_on=on.t<base.appearance_s;
  no_early=all(off.native(early_off,11)==0) && all(on.native(early_on,11)==0);
  q=struct('requested_gap_m',gap,'box_center',center,'prefix_matches',prefix,'no_early_intervention',no_early, ...
   'controls_valid',prefix && no_early,'off',off.metrics,'on',on.metrics);
  q.off_box_collision=off.metrics.collision && min([off.metrics.min_body_obstacle_gap_m,off.metrics.min_load_obstacle_gap_m,off.metrics.min_cable_obstacle_gap_m])<=0;
  q.contrast=q.controls_valid && q.off_box_collision && ~on.metrics.collision && on.metrics.arrived && strcmp(on.metrics.status,'goal_reached');
  q.off_payload_only_box_collision=q.off_box_collision && off.metrics.min_body_obstacle_gap_m>0 && ...
   min(off.metrics.min_load_obstacle_gap_m,off.metrics.min_cable_obstacle_gap_m)<=0;
  write_json(fullfile(folder,'comparison.json'),q);
  if isempty(pairs),pairs=q;else,pairs(end+1)=q;end %#ok<AGROW>
 end
end
report=struct('protocol',base,'calibration',calibration,'pairs',pairs,'alignment',info, ...
 'scope','Exploratory MATLAB truth-feedback search; all cases retained, unchanged hardware v5. Geometry scoring, not PhysX contact or hardware validation.');
write_json(fullfile(output_dir,'summary.json'),report);
snapshot_sources(info,output_dir,fileparts(root));
fprintf('BOUNDARY_STAGE_COMPLETE=%s\n',output_dir);
end
function snapshot_sources(info,folder,repo)
for record=info.source_sha256
 path=record.path;relative=path(numel(repo)+2:end);target=fullfile(folder,'source_snapshot',relative);
 parent=fileparts(target);if ~isfolder(parent),mkdir(parent);end;copyfile(path,target);
end
path=[mfilename('fullpath') '.m'];target=fullfile(folder,'source_snapshot','matlab-trajectory-sim','demo_native_pendulum_boundary.m');copyfile(path,target);
end
function save_case(L,folder,name)
save(fullfile(folder,[name '.mat']),'L');write_native_pendulum_trace(L,fullfile(folder,[name '.csv']));
if ~isempty(L.pre_event_physics)
 fid=fopen(fullfile(folder,[name '_pre_event_1khz.csv']),'w');fprintf(fid,[repmat('%.17g,',1,34) '%.17g\n'],L.pre_event_physics');fclose(fid);
end
end
function write_json(path,value)
fid=fopen(path,'w');assert(fid>=0);fprintf(fid,'%s\n',jsonencode(value,'PrettyPrint',true));fclose(fid);
end
