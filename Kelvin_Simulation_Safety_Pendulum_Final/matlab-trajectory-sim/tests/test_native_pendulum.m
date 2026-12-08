function tests=test_native_pendulum
tests=functiontests(localfunctions);
end
function setupOnce(tc)
addpath(fileparts(fileparts(mfilename('fullpath'))));setup_paths();tc.TestData.info=build_native_pendulum();
end
function testNativeCMatchesIsaacAdapterFixtures(tc)
info=tc.TestData.info;fixtures=jsondecode(fileread(fullfile(info.export_directory,'native_fixtures.json')));
for a=1:numel(fixtures)
 f=fixtures(a);native_v5_mex('init',[f.enabled;0;.1;.1;.3;1;2;4;2]);
 for i=1:numel(f.steps)
  x=f.steps(i);actual=native_v5_mex('step',x.t,x.estimate,x.raw,x.seq,x.delivery,0);valid=x.finite;
  verifyEqual(tc,actual(valid),x.expected(valid),'AbsTol',2e-6);
 end
end
end
function testRecoveryMatchesPythonFixtures(tc)
info=tc.TestData.info;fixtures=jsondecode(fileread(fullfile(info.export_directory,'recovery_fixtures.json')));
for a=1:numel(fixtures)
 s=native_recovery('init',info.manifest.recovery);[s,trigger]=native_recovery('trigger',s,0,2);verifyTrue(tc,trigger);
 f=fixtures(a);
 for i=1:numel(f.steps)
  x=f.steps(i);[s,u,rescan]=native_recovery('update',s,x.t,x.position,x.velocity,[x.front;Inf;x.back;Inf],1,x.age);
  verifyEqual(tc,s.state,x.state);verifyEqual(tc,s.reason,x.reason);verifyEqual(tc,rescan,x.rescan);
  verifyEqual(tc,~isempty(u),x.override_valid);
  if x.override_valid,verifyEqual(tc,u,x.override,'AbsTol',1e-12);end
  verifyEqual(tc,native_recovery('filter',s,[.8;0]),x.filtered,'AbsTol',1e-12);
 end
end
end
function test4717ProfileAndUnchangedRates(tc)
pid=tc.TestData.info.pid;verifyTrue(tc,contains(pid.profile,'47-17'));
verifyEqual(tc,pid.thrust_to_torque_m,.0069928948992470565,'AbsTol',1e-8);
verifyEqual(tc,pid.velocity_gains,[25 1 0]);verifyEqual(tc,[pid.main_hz,pid.position_hz,pid.attitude_hz],[1000 100 500]);
end
function testUnloadedAndLoadedEquilibrium(tc)
h=native_pendulum_params(tc.TestData.info.manifest);
for mass=[0 .005]
 h.load_mass=mass;y=pendulum_initial_state([2;2],0,h);u=[(h.mass+mass)*h.gravity;zeros(9,1)];[dy,d]=pendulum_rhs(y,u,h);
 verifyEqual(tc,dy,zeros(19,1),'AbsTol',1e-12);verifyEqual(tc,d.tension,mass*h.gravity,'AbsTol',1e-12);
end
end
function testFloorReturnAndFiniteHeightBox(tc)
M=tc.TestData.info.manifest;h=native_pendulum_params(M);h.ceiling=10;
p=default_params();p.map.xlim=[-20 20];p.map.ylim=[-20 20];env=make_environment(p,{});
y=pendulum_initial_state([2;2],0,h);raw=native_pendulum_ranger(y,env,h,M);
verifyEqual(tc,raw,1285*ones(4,1));
env=make_environment(p,{obstacle_square([3.1 2],.6)});raw=native_pendulum_ranger(y,env,h,M);verifyEqual(tc,raw(1),784);
y(7:10)=[cosd(7.5);0;sind(7.5);0];raw=native_pendulum_ranger(y,make_environment(p,{}),h,M);verifyLessThan(tc,raw(1),800);
end
function testNoPhantomLoadCollision(tc)
h=native_pendulum_params(tc.TestData.info.manifest);h.load_mass=0;h.length=1;
p=default_params();env=make_environment(p,{});y=pendulum_initial_state([2;2],0,h);c=native_pendulum_clearance(y,env,h);
verifyEqual(tc,c.load,Inf);verifyEqual(tc,c.cable,Inf);verifyGreaterThan(tc,c.minimum,0);
end
function testClosedFormTensionForPresentation(tc)
h=native_pendulum_params(tc.TestData.info.manifest);h.initial_tilt_deg=[12;-8];
y=pendulum_initial_state([2;2],.4,h);y(11:13)=[.2;-.1;.3];q=y(14:16);
s=[.3;.2;.1];y(17:19)=s-q*(q'*s);u=[.35;1e-5;-2e-5;3e-6];[~,d]=pendulum_rhs(y,u,h);
R=pendulum_rotation(y(7:10));w=y(11:13);r=h.anchor_body;g=[0;0;-h.gravity];
a0=g+(R*[0;0;u(1)]+h.force_world)/h.mass;
alpha0=h.inertia\(u(2:4)+h.torque_body-cross(w,h.inertia*w));
anchor0=a0+R*(cross(alpha0,r)+cross(w,cross(w,r)));z=cross(r,R'*q);
predicted=(q'*(g-anchor0)+h.length*sum(y(17:19).^2))/(1/h.load_mass+1/h.mass+z'*(h.inertia\z));
verifyEqual(tc,d.tension,predicted,'AbsTol',1e-12);
end
function testEmptyNativeOffOnCommandsMatch(tc)
info=tc.TestData.info;h=native_pendulum_params(info.manifest);h.load_mass=.005;
p=default_params();p.map.xlim=[0 8];p.map.ylim=[0 8];env=make_environment(p,{});
c=struct('mode','off','speed',.1,'follow_speed',.1,'t_max',.4);
a=run_native_pendulum_simulation([2 4],[5 4],env,h,c,info);
c.mode='v5_recovery';b=run_native_pendulum_simulation([2 4],[5 4],env,h,c,info);
verifyFalse(tc,a.metrics.collision);verifyFalse(tc,b.metrics.collision);
verifyEqual(tc,a.command,b.command,'AbsTol',1e-12);verifyEqual(tc,a.state,b.state,'AbsTol',1e-10);
verifyEqual(tc,b.metrics.interventions,0);verifyEqual(tc,b.metrics.recovery_cycles,0);
end
function testStopAtArrivalKeepsTerminalHoldOutsideStudy(tc)
info=tc.TestData.info;h=native_pendulum_params(info.manifest);
p=default_params();p.map.xlim=[0 12];p.map.ylim=[0 8];env=make_environment(p,{});
c=struct('mode','off','speed',.3,'follow_speed',.1,'t_max',5,'stop_at_arrival',true);
L=run_native_pendulum_simulation([3 4],[3.3 4],env,h,c,info);
verifyEqual(tc,L.metrics.status,'goal_reached');verifyTrue(tc,L.metrics.arrived);
verifyEqual(tc,L.metrics.observation_end_s,L.metrics.arrival_s,'AbsTol',1e-12);
verifyFalse(tc,any(strcmp(L.phase,'hold')));verifyLessThan(tc,max(abs(L.state(:,3)-h.height)),.03);
end
function testObstacleGapsAreSeparateFromFloor(tc)
info=tc.TestData.info;h=native_pendulum_params(info.manifest);
p=default_params();p.map.xlim=[0 12];p.map.ylim=[0 8];env=make_environment(p,{obstacle_square([5 4],.6)});
y=pendulum_initial_state([3;4],0,h);c=native_pendulum_clearance(y,env,h);
verifyEqual(tc,c.body_obstacle,1.63,'AbsTol',1e-12);verifyEqual(tc,c.load_obstacle,1.69,'AbsTol',1e-12);
verifyLessThan(tc,c.load,.18);verifyGreaterThan(tc,c.cable_obstacle,1.69);
h.load_mass=0;c=native_pendulum_clearance(y,env,h);verifyEqual(tc,c.load_obstacle,Inf);verifyEqual(tc,c.cable_obstacle,Inf);
end
function testPopupUsesSampleTimeAndDelayedDelivery(tc)
info=tc.TestData.info;h=native_pendulum_params(info.manifest);h.length=.2;
p=default_params();p.map.xlim=[0 12];p.map.ylim=[0 8];env=make_environment(p,{});
env.scheduled=struct('time',.22,'obstacle',obstacle_square([4.1 4],.6));
c=struct('mode','off','speed',.3,'follow_speed',.1,'experiment','hover','observe_s',.44,'t_max',1);
L=run_native_pendulum_simulation([3 4],[6 4],env,h,c,info);
verifyTrue(tc,all(isinf(L.obstacle_clearance(L.t<.22-1e-9,1))));
verifyTrue(tc,all(isfinite(L.obstacle_clearance(L.t>=.22-1e-9,1))));
first=find(L.raw_mm(:,1)<1000,1);verifyNotEmpty(tc,first);verifyEqual(tc,L.t(first),.4,'AbsTol',1e-12);
verifyEqual(tc,size(L.pre_event_physics),[220 35]);
verifyEqual(tc,L.pre_event_physics(:,1),(0:.001:.219)','AbsTol',1e-12);
verifyFalse(tc,L.metrics.collision);
end
function testSteadyCruiseInitializationDoesNotChangeController(tc)
info=tc.TestData.info;h=native_pendulum_params(info.manifest);h.length=.2;
p=default_params();p.map.xlim=[0 12];p.map.ylim=[0 8];env=make_environment(p,{});
c=struct('mode','off','speed',.75,'follow_speed',.1,'t_max',.4,'initial_forward_speed',.75);
a=run_native_pendulum_simulation([3 4],[9 4],env,h,c,info);
c.mode='v5_recovery';b=run_native_pendulum_simulation([3 4],[9 4],env,h,c,info);
verifyEqual(tc,a.state,b.state,'AbsTol',1e-10);verifyEqual(tc,a.command,b.command,'AbsTol',1e-12);
verifyLessThan(tc,max(abs(a.state(:,4)-.75)),1e-4);verifyLessThan(tc,max(abs(a.state(:,3)-.3)),1e-4);
verifyEqual(tc,b.metrics.interventions,0);verifyLessThan(tc,b.metrics.max_swing_deg,.01);
verifyEqual(tc,a.state(1,1),3,'AbsTol',1e-6);
end
