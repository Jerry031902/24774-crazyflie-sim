function export_final_project_examples(root,rounds)
% Reporting-only export of existing MAT recordings; never reruns a simulation.
if nargin<2,rounds={'B','C'};end
for round=rounds
    directory=fullfile(root,['run-20261125-' round{1}]);
    if ~exist(fullfile(directory,'campaign.mat'),'file'),continue;end
    tests=load(fullfile(directory,'tests.mat'),'tests');
    verification=struct('matlab_version',version,'test_count',numel(tests.tests), ...
        'tests_passed',all([tests.tests.Passed]),'scope','First-order horizontal MATLAB model, not PID/PhysX');
    fid=fopen(fullfile(directory,'verification.json'),'w');
    fprintf(fid,'%s\n',jsonencode(verification));fclose(fid);
    seed=401;if strcmp(round{1},'C'),seed=403;end
    if strcmp(round{1},'D'),seed=811;end
    for scenario={'multi','late_drift','corridor'}
        for method={'legacy','motion_guard','cbf_scalar','cbf_vector'}
            name=sprintf('%s_%s_seed%d',scenario{1},method{1},seed);
            f=fullfile(directory,[name '.mat']);d=load(f,'L','env','p');L=d.L;
            table=array2table([L.t,L.x,L.psi,L.u_body,L.safety_state,L.ground_velocity], ...
                'VariableNames',{'t','x','y','vx','vy','yaw','ux_body','uy_body','state','ground_vx','ground_vy'});
            writetable(table,fullfile(directory,[name '_trajectory.csv']));
            envelope=struct('obstacles',{d.env.obstacles},'radius',d.p.radius, ...
                'xlim',d.env.xlim,'ylim',d.env.ylim,'events',L.safety_events);
            fid=fopen(fullfile(directory,[name '_geometry.json']),'w');
            fprintf(fid,'%s\n',jsonencode(envelope));fclose(fid);
        end
    end
end
end
