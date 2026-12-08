function tests=test_motion_coverage
tests=functiontests(localfunctions);
end
function setupOnce(~)
addpath(fileparts(fileparts(mfilename('fullpath'))));setup_paths();
end
function testZeroCommandMovingIntoBlindSector(tc)
p=default_params();p.ranger.noise=0;
x=[2;2;.2;.2];f=ranger_frame(inf(4,1),0,.1,x(1:2),0,1);
[data,~]=range_processing(f,[],.1,p);
legacy=primary_monitor(data,x,0,[0;0],0,x(3:4),.1,p);
verifyFalse(tc,legacy.trip);
p.safety.require_motion_coverage=true;
a=primary_monitor(data,x,0,[0;0],0,x(3:4),.1,p);
h=struct('primary_time',.1,'navigator_time',.1,'navigator_required',true, ...
    'last_seq',0,'last_sample_time',-Inf);
b=backup_monitor(f,x,0,x(3:4),.1,h,p);
verifyEqual(tc,a.reason,'unobserved_motion');
verifyEqual(tc,b.reason,'unobserved_motion');
end
function testStoppedScanAndCoveredMotionRemainAllowed(tc)
p=default_params();p.safety.require_motion_coverage=true;
for v={[0;0],[.2;0]}
    x=[2;2;v{1}];f=ranger_frame(inf(4,1),0,.1,x(1:2),0,1);
    [d,~]=range_processing(f,[],.1,p);
    m=primary_monitor(d,x,0,[0;0],0,v{1},.1,p);
    verifyFalse(tc,m.trip);
end
end
