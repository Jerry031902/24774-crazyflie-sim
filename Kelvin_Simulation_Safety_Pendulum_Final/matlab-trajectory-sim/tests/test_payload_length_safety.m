function tests=test_payload_length_safety
tests=functiontests(localfunctions);
end
function setupOnce(tc)
addpath(fileparts(fileparts(mfilename('fullpath'))));setup_paths();tc.TestData.info=build_native_pendulum();
end
function t=table_fixture()
r=struct('length_m',.1,'gain_s',.33,'calibration_passed',true,'validation_passed',true);
t=struct('load_mass_kg',.005,'body_mass_kg',.03,'anchor_body_m',[0;0;-.015], ...
 'distance_margin_m',.01,'max_speed_m_s',1,'records',repmat(r,1,3));
for j=1:3,t.records(j).length_m=.05+.05*j;end
end
function testFullReachContainsPayloadAndCableWithoutAngleMeasurement(tc)
h=native_pendulum_params(tc.TestData.info.manifest);h.length=.2;R=payload_length_safety('radius',h);
verifyEqual(tc,R,.225,'AbsTol',1e-12);
for a=linspace(-pi,pi,31)
 for b=linspace(-pi,pi,17)
  rot=[cos(a) 0 sin(a);0 1 0;-sin(a) 0 cos(a)];q=[sin(b);0;-cos(b)];anchor=rot*h.anchor_body;
  load=anchor+h.length*q;
  verifyLessThanOrEqual(tc,norm(load)+h.load_radius,R+1e-12);
  for z=[0 .25 .5 .75 1]
   verifyLessThanOrEqual(tc,norm(anchor+z*h.length*q)+h.cable_radius,R+1e-12);
  end
 end
end
end
function testThresholdAndRecoveryIncreaseByLength(tc)
h=native_pendulum_params(tc.TestData.info.manifest);t=table_fixture();h.length=.1;
a=payload_length_safety('init',h,t);h.length=.2;b=payload_length_safety('init',h,t);
for v=[0 .1 .5 1]
 verifyEqual(tc,payload_length_safety('distance',b,v),payload_length_safety('distance',a,v),'AbsTol',1e-12);
end
c=payload_length_safety('recovery',b,tc.TestData.info.manifest.recovery);
verifyEqual(tc,c.scan_front_range_m,.45,'AbsTol',1e-12);
tt=t;tt.records(3).length_m=.25;h.length=.25;long=payload_length_safety('init',h,tt);
verifyEqual(tc,payload_length_safety('distance',long,1)-payload_length_safety('distance',b,1),.02,'AbsTol',1e-12);
verifyEqual(tc,c.maximum_cycles,2);verifyEqual(tc,c.retreat_speed_m_s,.1);
end
function testNoReadoutDoesNotBecomeStaleAndUnsupportedLengthRejected(tc)
h=native_pendulum_params(tc.TestData.info.manifest);h.length=.2;s=payload_length_safety('init',h,table_fixture());
[s,stop]=payload_length_safety('check',s,0,Inf,.3,.3);verifyFalse(tc,stop);verifyEqual(tc,s.interventions,0);
[s,stop]=payload_length_safety('check',s,0,.1,.3,0);verifyFalse(tc,stop);verifyEqual(tc,s.interventions,0);
[s,stop]=payload_length_safety('check',s,0,.5,.3,.3);verifyTrue(tc,stop);verifyEqual(tc,s.interventions,1);
h.length=.3;verifyError(tc,@()payload_length_safety('init',h,table_fixture()),'payloadLength:uncalibrated');
end
function testLongerCableChangesDecisionInAdditionalBand(tc)
h=native_pendulum_params(tc.TestData.info.manifest);t=table_fixture();h.length=.2;
a=payload_length_safety('init',h,t);t.records(3).length_m=.25;h.length=.25;b=payload_length_safety('init',h,t);
[~,short_stop]=payload_length_safety('check',a,0,.56,.3,.3);
[~,long_stop]=payload_length_safety('check',b,0,.56,.3,.3);
verifyFalse(tc,short_stop);verifyTrue(tc,long_stop);
end
function testNewModeDoesNotChangeClearFlight(tc)
info=tc.TestData.info;h=native_pendulum_params(info.manifest);h.length=.2;
p=default_params();p.map.xlim=[0 12];p.map.ylim=[0 8];env=make_environment(p,{});
c=struct('mode','v5_recovery','speed',.3,'follow_speed',.1,'t_max',.3,'initial_forward_speed',.3);
a=run_native_pendulum_simulation([3 4],[9 4],env,h,c,info);
c.mode='payload_recovery';c.payload_safety_table=table_fixture();b=run_native_pendulum_simulation([3 4],[9 4],env,h,c,info);
verifyEqual(tc,a.state,b.state,'AbsTol',1e-12);verifyEqual(tc,a.command,b.command,'AbsTol',1e-12);
verifyEqual(tc,b.metrics.total_interventions,0);
end
