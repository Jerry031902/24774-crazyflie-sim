function final_project_campaign(output_dir,round)
%FINAL_PROJECT_CAMPAIGN Frozen Nov25 protocol. Simulation only, no hardware.
root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
if nargin<2,round='B';end
assert(ismember(round,{'B','C','D'}),'Unknown preregistered round');
addpath(root);setup_paths();
assert(~exist(output_dir,'dir'),'Use a new output directory');mkdir(output_dir);
repo=fileparts(root);
copyfile(fullfile(repo,'sim','SAFETY_FINAL_PROJECT_PROTOCOL.md'),fullfile(output_dir,'PROTOCOL.md'));
if ismember(round,{'C','D'})
    copyfile(fullfile(repo,'sim','SAFETY_HANDOFF_PROTOCOL.md'),fullfile(output_dir,'HANDOFF_PROTOCOL.md'));
end
if strcmp(round,'D'),copyfile(fullfile(repo,'sim','CBF_UNLOADED_PROTOCOL.md'),fullfile(output_dir,'UNLOADED_PROTOCOL.md'));end
copyfile(fullfile(root,'src'),fullfile(output_dir,'source'));
copyfile(fullfile(root,'tests'),fullfile(output_dir,'tests'));
tests=runtests(fullfile(root,'tests'));save(fullfile(output_dir,'tests.mat'),'tests');
assert(all([tests.Passed]),'Regression gate failed');
methods={'off','legacy','motion_guard','cbf_scalar','cbf_vector'};
base=default_params();base.seed=101;
if ismember(round,{'C','D'}),base.nav.v_turn=base.safety.approach_speed;end
if strcmp(round,'D'),base.safety.preserve_coverage_plan=true;end
rows=struct([]);
if strcmp(round,'B')
for speed=[.1 .3 .5 .8]
    for gap=[.2 .4 .8]
        for j=1:numel(methods)
            p=configure(base,methods{j});p.ranger.noise=0;
            p.nav.v_cruise=speed;p.nav.v_follow=min(speed,.3);
            p.bench=struct('duration',5,'clearance',gap,'speed',speed);
            L=cbf_wall_bench(p,[speed;0]);
            name=sprintf('wall_v%.1f_g%.1f',speed,gap);
            row=metrics(L,p,'E2',name,methods{j},101);
            row.min_clearance=min(L.gap);row.success=~L.collided && norm(L.x(end,3:4))<=p.safety.stop_speed;
            row.initial_speed=speed;row.initial_gap=gap;
            rows=append(rows,row);save(fullfile(output_dir,[name '_' methods{j} '.mat']),'L','p','row');
            writetable(struct2table(rows,'AsArray',true),fullfile(output_dir,'results.csv'));
            fprintf('E2 %s %s collision=%d stopped=%d gap=%.3f\n',name,methods{j},row.collided,row.success,row.min_clearance);
        end
    end
end
end
scenarios={'clear','single','multi','corridor','popup','late_drift'};
seeds=[101 401 402];if strcmp(round,'C'),seeds=[101 403 404];end
if strcmp(round,'D'),seeds=[101 811 812 813];end
for seed=seeds
    for c=1:numel(scenarios)
        for j=1:numel(methods)
            p=configure(base,methods{j});p.seed=seed;p.t_max=150;
            [start,wp,goal,env,p]=mission(scenarios{c},p);
            L=run_simulation(start,wp,goal,env,p);
            stage='E3_development';if seed~=101,stage='E3_evaluation';end
            row=metrics(L,p,stage,scenarios{c},methods{j},seed);
            m=compute_metrics(L,env,p);row.min_clearance=m.min_clearance;
            row.success=m.arrived && ~m.collided;row.finish_s=m.t_finish;
            row.final_goal_distance=norm(L.x(end,1:2)-goal);
            if ~isempty(L.obstacle_events)
                row.encounter_gap=L.obstacle_events(1).gap;
                row.encounter_speed=L.obstacle_events(1).speed;
            end
            rows=append(rows,row);
            save(fullfile(output_dir,sprintf('%s_%s_seed%d.mat',scenarios{c},methods{j},seed)),'L','p','row','env');
            writetable(struct2table(rows,'AsArray',true),fullfile(output_dir,'results.csv'));
            fprintf('%s %s %s seed=%d collision=%d success=%d duration=%.2f min_gap=%.3f\n', ...
                stage,scenarios{c},methods{j},seed,row.collided,row.success,row.duration_s,row.min_clearance);
        end
    end
end
save(fullfile(output_dir,'campaign.mat'),'rows','methods','scenarios','round');
fprintf('FINAL_PROJECT_CAMPAIGN_COMPLETE %s\n',output_dir);
end

function p=configure(p,name)
p.safety.enabled=~strcmp(name,'off');p.safety.method='supervisor';
p.safety.require_motion_coverage=ismember(name,{'motion_guard','cbf_scalar','cbf_vector'});
p.safety.preserve_coverage_plan=p.safety.preserve_coverage_plan && p.safety.require_motion_coverage;
if startsWith(name,'cbf_')
    p.safety.method='cbf';p.safety.cbf.variant='scalar';
    if strcmp(name,'cbf_vector'),p.safety.cbf.variant='vector_guarded';end
end
end

function [start,wp,goal,env,p]=mission(name,p)
start=[1.5 4];wp=[];goal=[8.5 4];obs={};
switch name
    case 'clear'
    case {'single','late_drift'}
        obs={obstacle_square([5 4.25],1)};
        if strcmp(name,'late_drift')
            p.velocity_drift_profile=[13.1 0 0;13.3 0 .6;14.8 0 .6;15 0 0];
        end
    case 'multi'
        start=[.8 .8];wp=[3.4 4.2;6.6 2;9.4 3.8];goal=[6.4 6.4];
        obs={obstacle_square([2.5 3],1),obstacle_rect([5.5 4],[.2 3.4]), ...
            obstacle_circle([8 2.9],.3),obstacle_rect([7.6 5.3],[1.6 .5])};
    case 'corridor'
        % 0.8 m corridor, 0.33 m centred body gap each side; finite entry/exit.
        obs={obstacle_rect([5 2.8],[3 1.6]),obstacle_rect([5 5.2],[3 1.6])};
    case 'popup'
    otherwise,error('Unknown mission');
end
env=make_environment(p,obs);
if strcmp(name,'popup'),env=schedule_obstacle(env,obstacle_rect([4.2 4],[.5 1]),4);end
end

function r=metrics(L,p,stage,scenario,method,seed)
tv=sum(vecnorm(diff(L.u_body),2,2));
% World-frame command variation, so yaw changes do not corrupt comparisons.
world=[cos(L.psi).*L.u_body(:,1)-sin(L.psi).*L.u_body(:,2), ...
       sin(L.psi).*L.u_body(:,1)+cos(L.psi).*L.u_body(:,2)];
tv=sum(vecnorm(diff(world),2,2));
stop=find(vecnorm(L.x(:,3:4),2,2)<=p.safety.stop_speed,1);
stop_time=NaN;if ~isempty(stop),stop_time=L.t(stop);end
cpu=L.cbf_solve_time_s(L.cbf_checked);cpu=sort(cpu);p95=0;
if ~isempty(cpu),p95=1e3*cpu(max(1,ceil(.95*numel(cpu))));end
r=struct('stage',stage,'scenario',scenario,'method',method,'seed',seed, ...
    'collided',L.collided,'success',false,'duration_s',L.t(end),'finish_s',NaN, ...
    'min_clearance',NaN,'final_goal_distance',NaN,'initial_speed',NaN,'initial_gap',NaN, ...
    'first_stop_s',stop_time,'max_forward_travel',max(L.x(:,1))-L.x(1,1), ...
    'final_speed',norm(L.x(end,3:4)), ...
    'hold_s',nnz(L.safety_state==3)*p.dt, ...
    'brakes',nnz(strcmp({L.safety_events.type},'brake')), ...
    'command_TV',tv,'cbf_infeasible_steps',nnz(L.cbf_checked & ~L.cbf_feasible), ...
    'cbf_modified_s',nnz(L.cbf_active & L.command_accepted)*p.dt, ...
    'solver_p95_ms',p95,'encounter_gap',NaN,'encounter_speed',NaN, ...
    'safety_error',L.safety_last_error);
end

function rows=append(rows,row)
if isempty(rows),rows=row;else,rows(end+1)=row;end
end
