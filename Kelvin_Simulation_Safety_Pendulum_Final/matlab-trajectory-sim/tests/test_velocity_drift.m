function tests = test_velocity_drift
tests = functiontests(localfunctions);
end

function setupOnce(~)
addpath(fileparts(fileparts(mfilename('fullpath')))); setup_paths();
end

function testInterpolationAndOutsideSupport(tc)
p.velocity_drift_profile=[1 0 0; 2 .2 -.4; 3 .2 -.4; 4 0 0];
w=sample_velocity_drift([0 1 1.5 2.5 3.5 4 5],p);
verifyEqual(tc,w,[0 0;0 0;.1 -.2;.2 -.4;.1 -.2;0 0;0 0],'AbsTol',1e-12);
end

function testRejectsAmbiguousOrDiscontinuousProfile(tc)
profiles={[1 0 0;1 0 0], [0 .1 0;1 0 0], [0 0 0;1 NaN 0], ...
    [-1 0 0;1 0 0], [0 0;1 0]};
for k=1:numel(profiles)
    p.velocity_drift_profile=profiles{k};
    verifyError(tc,@()sample_velocity_drift(0,p),'sample_velocity_drift:invalidProfile');
end
end

function testAbsentAndExplicitZeroProfilesPreserveBaseline(tc)
p=default_params();p.t_max=.8;p.ranger.noise=0;
env=make_environment(p,{});
a=run_simulation([1 4],[],[9 4],env,p);
p.velocity_drift_profile=[0 0 0;1 0 0];
b=run_simulation([1 4],[],[9 4],env,p);
verifyEqual(tc,a.x,b.x);verifyEqual(tc,a.u_body,b.u_body);
verifyEqual(tc,a.ranges,b.ranges);verifyEqual(tc,a.wind,b.wind);
verifyEqual(tc,a.safety_state,b.safety_state);
end

function testActualPlantAndNoScheduleLeakBeforeOnset(tc)
p=default_params();p.t_max=1.6;p.ranger.noise=0;p.safety.enabled=false;
env=make_environment(p,{});
a=run_simulation([1 4],[],[9 4],env,p);
p.velocity_drift_profile=[1 0 0;1.2 0 .2;1.4 0 .2;1.6 0 0];
b=run_simulation([1 4],[],[9 4],env,p);
before=b.t<=1;
verifyEqual(tc,a.x(before,:),b.x(before,:));
verifyEqual(tc,a.u_body(before,:),b.u_body(before,:));
verifyEqual(tc,b.wind,sample_velocity_drift(b.t,p),'AbsTol',1e-12);
% Position change uses the NEW model velocity plus the scheduled drift.
expected=(b.x(2:end,3:4)+b.wind(1:end-1,:))*p.dt;
verifyEqual(tc,diff(b.x(:,1:2)),expected,'AbsTol',1e-12);
end
