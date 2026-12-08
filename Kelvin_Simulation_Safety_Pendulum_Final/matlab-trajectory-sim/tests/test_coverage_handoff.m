function tests=test_coverage_handoff
tests=functiontests(localfunctions);
end
function setupOnce(~)
addpath(fileparts(fileparts(mfilename('fullpath'))));setup_paths();
end
function [p,s,x,a,b]=fixture()
p=default_params();p.safety.preserve_coverage_plan=true;
x=[2;2;.035;0];s=safety_init(x,0);s.state='NORMAL';s.last_nominal=[0;.3];
a=struct('trip',false,'reason','');b=struct('trip',true,'reason','unobserved_motion');
end
function testPauseStillBrakesAndNeedsFreshPackets(tc)
[p,s,x,a,b]=fixture();[s,accept,~]=command_arbiter(s,a,b,x,x(3:4),0,1,p);
verifyFalse(tc,accept);verifyTrue(tc,s.coverage_pause);verifyFalse(tc,s.need_replan);
verifyEqual(tc,s.state,'BRAKE');
b.trip=false;x(3:4)=0;
for k=1:3
    [s,accept,resume]=command_arbiter(s,a,b,x,x(3:4),k*.1,k+1,p);
    verifyFalse(tc,accept);
end
verifyEqual(tc,s.state,'RECOVER');verifyFalse(tc,resume);
end
function testDistanceFaultInvalidatesPausedPlan(tc)
[p,s,x,a,b]=fixture();[s,~,~]=command_arbiter(s,a,b,x,x(3:4),0,1,p);
b.reason='hard_distance';[s,~,~]=command_arbiter(s,a,b,x,x(3:4),.1,2,p);
verifyTrue(tc,s.need_replan);verifyFalse(tc,s.coverage_pause);
end
function testTooLongOrTooFarPauseRequiresReplan(tc)
for cause=1:2
    [p,s,x,a,b]=fixture();[s,~,~]=command_arbiter(s,a,b,x,x(3:4),0,1,p);
    t=.1;if cause==1,t=1.01;else,x(1)=x(1)+.021;end
    [s,~,~]=command_arbiter(s,a,b,x,x(3:4),t,2,p);
    verifyTrue(tc,s.need_replan);verifyFalse(tc,s.coverage_pause);
end
end
function testFastInterruptionDoesNotPreservePlan(tc)
[p,s,x,a,b]=fixture();x(3)=.1;
[s,~,~]=command_arbiter(s,a,b,x,x(3:4),0,1,p);
verifyTrue(tc,s.need_replan);verifyFalse(tc,s.coverage_pause);
end
