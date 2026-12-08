function tests = test_cbf
%TEST_CBF  Analytic scalar solution, plant checks, coverage and fallback.
tests = functiontests(localfunctions);
end

function setupOnce(tc)
addpath(fileparts(fileparts(mfilename('fullpath')))); setup_paths();
tc.TestData.p = default_params(); tc.TestData.p.ranger.noise=0;
end

function [data,x,p] = wall_case(p,gap,speed)
p.ranger.fov = 0;
x = [2;2;speed;0];
raw = gap+p.radius-p.ranger.offset(1)+p.safety.margin;
frame = ranger_frame([raw;Inf;Inf;Inf],0,0.1,x(1:2),0,1);
[data,~] = range_processing(frame,[],0.1,p);
end

function testAnalyticSpeedProjection(tc)
p = tc.TestData.p;
T = p.tau-p.dt; % Exact zero-target tail ratio below acceleration saturation.
gamma = 1-exp(-p.safety.cbf.rate*p.dt);
% Choose h so its permitted contraction is half the nominal one-step travel.
% The analytic optimum is then exactly half the requested command speed.
gap = T*.5+p.dt*.5/(2*gamma);
[data,x,p] = wall_case(p,gap,.5);
[u,d] = cbf_filter(data,x,0,[.5;0],x(3:4),.1,p);
expected = .25;
verifyTrue(tc,d.checked && d.feasible && d.active);
verifyEqual(tc,u,[expected;0],'AbsTol',1e-10);
verifyGreaterThanOrEqual(tc,min(d.residual(d.look)),-1e-10);
[next,~] = dynamics_step(x,0,u,0,[0;0],p);
actual_h = gap-(next(1)-x(1))-T*next(3);
verifyGreaterThanOrEqual(tc,actual_h-(1-gamma)*d.h(1),-1e-10);
end

function testClearCommandIsUnchanged(tc)
[data,x,p] = wall_case(tc.TestData.p,2,.3);
[u,d] = cbf_filter(data,x,0,[.5;0],x(3:4),.1,p);
verifyTrue(tc,d.feasible); verifyFalse(tc,d.active);
verifyEqual(tc,u,[.5;0],'AbsTol',1e-12);
end

function testOutsideSetAndAccelerationLimitsFailClosed(tc)
[data,x,p] = wall_case(tc.TestData.p,.01,.5);
[~,d] = cbf_filter(data,x,0,[.5;0],x(3:4),.1,p);
verifyFalse(tc,d.feasible); verifyEqual(tc,d.reason,'cbf_outside_set');
[data,x,p] = wall_case(tc.TestData.p,2,1);
[~,d] = cbf_filter(data,x,0,[0;0],x(3:4),.1,p);
verifyFalse(tc,d.feasible);
end

function testUnobservedAndInvalidCommandsAreNotRescuedByScaling(tc)
[data,x,p] = wall_case(tc.TestData.p,2,0);
[u,d] = cbf_filter(data,x,0,[.3;.3],x(3:4),.1,p);
verifyFalse(tc,d.feasible); verifyFalse(tc,d.checked);
verifyEqual(tc,d.reason,'unobserved_direction'); verifyEqual(tc,u,[.3;.3]);
data.ranges(1) = NaN;
[~,d] = cbf_filter(data,x,0,[.5;0],x(3:4),.1,p);
verifyFalse(tc,d.feasible); verifyEqual(tc,d.reason,'invalid_processed_ranges');
end

function testStopsAtWallWithTheActualPlant(tc)
p = tc.TestData.p; p.ranger.fov = 0;
x = [1;2;.5;0]; wall = 2; minimum = Inf;
for k = 1:350
    t = (k-1)*p.dt;
    raw = wall-x(1)-p.ranger.offset(1);
    f = ranger_frame([raw;Inf;Inf;Inf],t,t,x(1:2),0,k);
    [data,~] = range_processing(f,[],t,p);
    [u,d] = cbf_filter(data,x,0,[.5;0],x(3:4),t,p);
    verifyTrue(tc,d.feasible,sprintf('tick %d',k));
    verifyGreaterThanOrEqual(tc,min(d.residual(d.look)),-1e-8);
    [x,~] = dynamics_step(x,0,u,0,[0;0],p);
    minimum = min(minimum,wall-x(1)-p.radius);
end
verifyGreaterThanOrEqual(tc,minimum,p.safety.margin-1e-6);
verifyLessThan(tc,norm(x(3:4)),.01);
end

function testDirectionsAndYawPreserved(tc)
p = tc.TestData.p;
for yaw = [0 .2 1.4]
    for direction = [1 0;0 1;-1 0;0 -1]'
        v = rot2d(yaw)*(.3*direction);
        x = [2;2;v]; f = ranger_frame(ones(4,1),0,.1,x(1:2),yaw,1);
        [data,~] = range_processing(f,[],.1,p);
        [u,d] = cbf_filter(data,x,yaw,.5*direction,v,.1,p);
        verifyTrue(tc,d.feasible);
        verifyLessThanOrEqual(tc,norm(u),.5+1e-10);
        verifyEqual(tc,u,.5*d.scale*direction,'AbsTol',1e-10);
    end
end
end

function testRawBackupKeepsAuthority(tc)
p = tc.TestData.p; p.safety.method = 'cbf';
x = [2;2;.5;0]; nav = navigator_init([2 2],[9 2]);
s = safety_init(x,0); s.state = 'NORMAL'; s.last_pos = x(1:2)-.1*x(3:4);
f = ranger_frame([.15;Inf;Inf;Inf],0,.1,x(1:2),0,1);
availability = struct('primary',true,'navigator',true,'processed_bias',10);
[u,~,~,s,d] = safety_step(nav,s,x,0,f,.1,p,availability);
verifyTrue(tc,d.backup.trip); verifyFalse(tc,d.accepted);
verifyEqual(tc,s.source,'backup'); verifyEqual(tc,u,[0;0],'AbsTol',1e-12);
end

function testFaultRecoveryAndCertificates(tc)
p = tc.TestData.p; p.safety.method = 'cbf'; p.t_max = 35;
env = make_environment(p,{});
for name = {'ranger_dropout','primary_timeout','navigator_timeout'}
    faults = struct(); faults.(name{1}) = [3 4];
    L = run_simulation([1 4],[],[9 4],env,p,faults);
    verifyTrue(tc,L.arrived,name{1}); verifyFalse(tc,L.collided);
    verifyEqual(tc,L.safety_last_error,'');
    accepted = L.command_accepted & L.cbf_checked & L.cbf_feasible;
    mask = L.cbf_look & repmat(accepted,1,4);
    verifyGreaterThanOrEqual(tc,min(L.cbf_residual(mask)),-1e-8);
    verifyTrue(tc,any(strcmp({L.safety_events.type},'brake')));
    audit = cbf_certificate_metrics(L,p);
    verifyEqual(tc,audit.actual_violations,0); verifyEqual(tc,audit.predicted_violations,0);
end
end

function testConstantObservedDriftAndHold(tc)
p = tc.TestData.p; p.safety.method = 'cbf'; p.wind = [.08;0]; p.t_max = 8;
env = make_environment(p,{});
L = run_simulation([2 4],[],[9 4],env,p,struct('primary_timeout',[3 8]));
audit = cbf_certificate_metrics(L,p);
verifyEqual(tc,audit.actual_violations,0); verifyFalse(tc,L.collided);
late = L.t > 6;
verifyLessThan(tc,max(vecnorm(L.ground_velocity(late,:),2,2)),p.safety.stop_speed);
end
