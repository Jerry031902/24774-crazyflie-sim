function tests=test_cbf_vector
tests=functiontests(localfunctions);
end

function setupOnce(tc)
addpath(fileparts(fileparts(mfilename('fullpath'))));setup_paths();
p=default_params();p.ranger.noise=0;p.safety.cbf.variant='vector';tc.TestData.p=p;
end

function testAnalyticProjectionAndInfeasiblePolytope(tc)
A=[eye(2);-eye(2)];b=ones(4,1);
[u,ok]=project_polytope_2d([2;.3],A,b);
verifyTrue(tc,ok);verifyEqual(tc,u,[1;.3],'AbsTol',1e-10);
[u,ok]=project_polytope_2d([2;2],A,b);
verifyTrue(tc,ok);verifyEqual(tc,u,[1;1],'AbsTol',1e-10);
[~,ok]=project_polytope_2d([0;0],[1 0;-1 0],[-1;-1]);verifyFalse(tc,ok);
[u,ok]=project_polytope_2d([1;1],[1 0;-1 0;0 1;0 -1],[0;0;1;1]);
verifyTrue(tc,ok);verifyEqual(tc,u,[0;1],'AbsTol',1e-10);
end

function testProjectionAgainstIndependentDenseFeasibleSamples(tc)
rng(907);[gx,gy]=meshgrid(linspace(-1,1,61));grid=[gx(:),gy(:)]';
for k=1:30
    angles=2*pi*rand(10,1);A=[cos(angles),sin(angles);eye(2);-eye(2)];
    b=[.1+.6*rand(10,1);ones(4,1)];z=2*randn(2,1);
    [u,ok,cost]=project_polytope_2d(z,A,b);
    verifyTrue(tc,ok);verifyLessThanOrEqual(tc,max(A*u-b),1e-8);
    points=grid(:,all(A*grid<=b,1));
    verifyLessThanOrEqual(tc,cost,min(sum((points-z).^2,1))+1e-8);
end
end

function testVectorModelPredictionCoverageAndBounds(tc)
p=tc.TestData.p;rng(3301);count=0;
for k=1:100
    psi=2*pi*rand();angle=(rand()-.5)*p.ranger.fov;
    nominal=.5*[cos(angle);sin(angle)];v=rot2d(psi)*(.4*nominal);
    x=[2;2;v];ranges=[.35+rand();2;2;2];
    f=ranger_frame(ranges,0,.1,x(1:2),psi,1);
    [data,~]=range_processing(f,[],.1,p);
    [u,d]=cbf_filter(data,x,psi,nominal,v,.1,p,[0;0]);
    if ~d.feasible,continue;end
    count=count+1;
    verifyLessThanOrEqual(tc,norm(u),norm(nominal)+1e-8);
    verifyLessThanOrEqual(tc,norm(rot2d(psi)*u-v)/p.tau,p.a_max+1e-8);
    [next,~]=dynamics_step(x,psi,u,0,[0;0],p);
    verifyEqual(tc,next(3:4),(1-p.dt/p.tau)*v+p.dt/p.tau*rot2d(psi)*u,'AbsTol',1e-10);
    verifyGreaterThanOrEqual(tc,min(d.residual),-1e-8);
    if norm(u)>1e-8
        a=acos(min(max([1 0;0 1;-1 0;0 -1]*u/norm(u),-1),1));
        verifyLessThanOrEqual(tc,min(a),p.ranger.fov/2+1e-7);
    end
end
verifyGreaterThan(tc,count,80);
end

function testSmoothObjectiveOnlyChangesCostNotSafetyConstraints(tc)
p=tc.TestData.p;x=[2;2;0;0];
f=ranger_frame(3*ones(4,1),0,.1,x(1:2),0,1);[data,~]=range_processing(f,[],.1,p);
p.safety.cbf.variant='smooth';
[u,d]=cbf_filter(data,x,0,[.5;0],[0;0],.1,p,[0;0]);
verifyTrue(tc,d.feasible);verifyEqual(tc,u,[.4;0],'AbsTol',1e-9);
verifyGreaterThanOrEqual(tc,min(d.residual),-1e-8);
end

function testActualNextStepAuditInMission(tc)
p=tc.TestData.p;p.safety.method='cbf';p.t_max=30;
for variant={'vector','smooth'}
    p.safety.cbf.variant=variant{1};env=make_environment(p,{});
    L=run_simulation([1 4],[],[5 4],env,p);
    verifyTrue(tc,L.arrived);verifyFalse(tc,L.collided);
    verifyEqual(tc,L.safety_last_error,'');
    a=cbf_certificate_metrics(L,p);
    verifyEqual(tc,a.actual_violations,0);verifyEqual(tc,a.predicted_violations,0);
end
end

function testExplicitStationaryModePreservesZeroCommandWithoutRelaxingMotion(tc)
p=tc.TestData.p;x=[2;2;.006;.006];
f=ranger_frame(3*ones(4,1),0,.1,x(1:2),0,1);[data,~]=range_processing(f,[],.1,p);
[~,old]=cbf_filter(data,x,0,[0;0],x(3:4),.1,p,[0;0]);
verifyFalse(tc,old.feasible);
p.safety.cbf.variant='vector_stop';
[u,d]=cbf_filter(data,x,0,[0;0],x(3:4),.1,p,[0;0]);
verifyTrue(tc,d.feasible && d.stationary_mode);verifyEqual(tc,u,[0;0]);
verifyGreaterThanOrEqual(tc,min(d.residual),-1e-8);
x(3:4)=[.04;.04];
[~,d]=cbf_filter(data,x,0,[0;0],x(3:4),.1,p,[0;0]);
verifyFalse(tc,d.stationary_mode);verifyFalse(tc,d.feasible);
x(3:4)=[.006;.006];
[~,d]=cbf_filter(data,x,0,[.1;0],x(3:4),.1,p,[0;0]);
verifyFalse(tc,d.stationary_mode);
data.ranges(1)=.05;
[~,d]=cbf_filter(data,x,0,[0;0],x(3:4),.1,p,[0;0]);
verifyFalse(tc,d.feasible);verifyFalse(tc,d.stationary_mode);
end

function testAlignedPolygonsPreserveClearNominalAtAnyYaw(tc)
p=tc.TestData.p;p.safety.cbf.variant='vector_aligned';
for psi=linspace(-pi,pi,19)
    for direction=[1 0;0 1;-1 0;0 -1]'
        nominal=.5*direction;v=rot2d(psi)*(.3*direction);x=[2;2;v];
        f=ranger_frame(3*ones(4,1),0,.1,x(1:2),psi,1);[data,~]=range_processing(f,[],.1,p);
        [u,d]=cbf_filter(data,x,psi,nominal,v,.1,p,[0;0]);
        verifyTrue(tc,d.feasible);verifyFalse(tc,d.active);
        verifyEqual(tc,u,nominal,'AbsTol',1e-9);
        verifyLessThanOrEqual(tc,norm(rot2d(psi)*u-v),p.a_max*p.tau+1e-9);
        verifyGreaterThanOrEqual(tc,min(d.residual),-1e-8);
    end
end
end

function testLinearToleranceDoesNotLeakPastAngularMonitor(tc)
p=tc.TestData.p;p.safety.cbf.variant='vector_aligned';x=[2;2;0;0];
f=ranger_frame(3*ones(4,1),0,.1,x(1:2),0,1);[data,~]=range_processing(f,[],.1,p);
angle=p.ranger.fov/2+4e-8;nominal=.024*[cos(angle);sin(angle)];
[u,d]=cbf_filter(data,x,0,nominal,[0;0],.1,p,[0;0]);
old=primary_monitor(data,x,0,u,0,[0;0],.1,p);
verifyTrue(tc,d.feasible);verifyEqual(tc,old.reason,'unobserved_direction');
p.safety.cbf.variant='vector_guarded';
[u,d]=cbf_filter(data,x,0,nominal,[0;0],.1,p,[0;0]);
new=primary_monitor(data,x,0,u,0,[0;0],.1,p);
verifyTrue(tc,d.feasible);verifyFalse(tc,new.trip);
verifyLessThanOrEqual(tc,norm(u),norm(nominal)+1e-9);
verifyGreaterThanOrEqual(tc,min(d.residual),-1e-8);
end
