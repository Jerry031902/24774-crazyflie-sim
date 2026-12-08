function results=demo_native_pendulum_alignment(output_dir)
% Version-alignment verification only; not payload-aware Safety optimization.
root=fileparts(mfilename('fullpath'));addpath(root);setup_paths();info=build_native_pendulum();
if nargin<1
 stamp=char(datetime('now','TimeZone','America/New_York','Format','yyyyMMdd_HHmmss'));
 output_dir=fullfile(fileparts(root),'output',['native_pendulum_alignment_' stamp]);
end
assert(~isfolder(output_dir),'Use a new output directory');mkdir(output_dir);
p=default_params();p.map.xlim=[0 12];p.map.ylim=[0 8];env=make_environment(p,{});
cases=struct('name',{},'mass',{},'experiment',{},'speed',{},'mode',{});
for mass=[0 .005]
 tag='unloaded';if mass>0,tag='loaded';end
 cases(end+1)=struct('name',[tag '_hover'],'mass',mass,'experiment','hover','speed',.1,'mode','off'); %#ok<AGROW>
 for speed=[.1 .3]
  cases(end+1)=struct('name',sprintf('%s_brake_v%03d',tag,round(speed*100)),'mass',mass,'experiment','braking','speed',speed,'mode','off'); %#ok<AGROW>
 end
end
for mode={'off','v5_recovery'}
 cases(end+1)=struct('name',['loaded_clear_' mode{1}],'mass',.005,'experiment','navigation','speed',.1,'mode',mode{1}); %#ok<AGROW>
end
results=struct([]);
for i=1:numel(cases)
 a=cases(i);h=native_pendulum_params(info.manifest);h.load_mass=a.mass;
 c=struct('mode',a.mode,'speed',a.speed,'follow_speed',.1,'experiment',a.experiment,'t_max',20,'observe_s',4);
 if strcmp(a.experiment,'hover'),c.observe_s=1;end
 fprintf('NATIVE_PENDULUM_CASE %d/%d %s\n',i,numel(cases),a.name);
 log=run_native_pendulum_simulation([3 4],[3.5 4],env,h,c,info);log.name=a.name;
 save(fullfile(output_dir,[a.name '.mat']),'log');write_trace(log,fullfile(output_dir,[a.name '.csv']));
 m=log.metrics;m.name=a.name;m.load_mass_kg=a.mass;m.experiment=a.experiment;m.speed_command_m_s=a.speed;m.mode=a.mode;
 if isempty(results),results=m;else,results(end+1)=m;end %#ok<AGROW>
 fprintf('  status=%s, collision=%d, arrived=%d, swing=%.3f deg\n',m.status,m.collision,m.arrived,m.max_swing_deg);
end
writetable(struct2table(results),fullfile(output_dir,'summary.csv'));
report=struct('cases',results,'alignment',info,'hardware_unchanged',true,'stock_ekf_used',false, ...
 'scope','MATLAB coupled dynamics + canonical native C/47-17 PID/recovery parity. No payload-aware Safety, PhysX or new hardware validation.');
fid=fopen(fullfile(output_dir,'summary.json'),'w');fprintf(fid,'%s\n',jsonencode(report,'PrettyPrint',true));fclose(fid);
figure('Visible','off','Position',[100 100 1100 750],'Color','white');tiledlayout(2,2);
for speed=[.1 .3]
 nexttile;hold on;
 for tag={'unloaded','loaded'}
  file=fullfile(output_dir,sprintf('%s_brake_v%03d.mat',tag{1},round(speed*100)));S=load(file,'log');L=S.log;
  use=L.t>=3;plot(L.t(use)-3,L.state(use,4),'DisplayName',tag{1});
 end
 grid on;xlabel('Time since zero reference (s)');ylabel('True forward velocity (m/s)');title(sprintf('%.1f m/s braking',speed));legend('Location','best');
end
nexttile;hold on;
for speed=[.1 .3]
 S=load(fullfile(output_dir,sprintf('loaded_brake_v%03d.mat',round(speed*100))),'log');L=S.log;
 swing=acosd(max(-1,min(1,-L.state(:,16))));plot(L.t,swing,'DisplayName',sprintf('%.1f m/s',speed));
end
grid on;xlabel('Navigation-stage time (s)');ylabel('Payload swing angle (deg)');title('Loaded response; no payload-aware control');legend('Location','best');
nexttile;hold on;
for mode={'off','v5_recovery'}
 S=load(fullfile(output_dir,['loaded_clear_' mode{1} '.mat']),'log');L=S.log;
 plot(L.state(:,1),L.state(:,2),'DisplayName',strrep(mode{1},'_',' '));
end
plot(3.5,4,'kp','MarkerSize',12,'DisplayName','Goal');ylim([3.9 4.1]);grid on;xlabel('True X (m)');ylabel('True Y (m)');title('Loaded empty-area navigation');legend('Location','best');
sgtitle('Native-v5 pendulum version alignment | MATLAB, truth feedback');exportgraphics(gcf,fullfile(output_dir,'alignment_verification.png'),'Resolution',180);close(gcf);
fprintf('NATIVE_PENDULUM_ALIGNMENT_COMPLETE=%s\n',output_dir);
end
function write_trace(L,path)
Y=L.state;N=size(Y,1);P=zeros(N,3);V=P;swing=zeros(N,1);yaw=zeros(N,1);
for j=1:N,k=pendulum_kinematics(Y(j,:)',L.params);P(j,:)=k.load';V(j,:)=k.load_velocity';swing(j)=k.swing_deg;yaw(j)=rad2deg(k.yaw);end
if L.params.load_mass==0,P(:)=NaN;V(:)=NaN;swing(:)=NaN;end
names={'time_s','body_x_m','body_y_m','body_z_m','body_vx_m_s','body_vy_m_s','body_vz_m_s', ...
 'load_x_m','load_y_m','load_z_m','load_vx_m_s','load_vy_m_s','load_vz_m_s','swing_deg', ...
 'command_forward_m_s','command_left_m_s','command_yaw_rate_rad_s','body_gap_m','load_gap_m','cable_gap_m','ranger_age_s'};
t=array2table([L.t,Y(:,1:6),P,V,swing,L.command,L.clearance,L.range_age_s],'VariableNames',names);
t.body_yaw_deg=yaw;t.recovery_state=L.recovery_state;t.phase=L.phase;
fields=L.control_alignment.manifest.native_fields;
for j=1:numel(fields),t.(['native_' fields{j}])=L.native(:,j);end
writetable(t,path);
end
