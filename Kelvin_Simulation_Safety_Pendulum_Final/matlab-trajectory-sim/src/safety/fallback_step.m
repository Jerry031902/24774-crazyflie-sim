function [u_body, yaw_rate] = fallback_step(s, x, psi, ground_velocity, p)
%FALLBACK_STEP  Brake ground motion; then hold the stopped position.
% Drift is inferred from observed displacement, never read from p.wind/truth.
u_body = [0;0]; yaw_rate = 0;
if any(~isfinite([x(:); psi; ground_velocity(:)])), return; end
target = -(ground_velocity-x(3:4));
mode = 'zero_target';
if isfield(p.safety,'brake_mode'), mode = p.safety.brake_mode; end
assert(ismember(mode,{'zero_target','max_decel'}),'fallback_step:brakeMode', ...
    'Unknown brake mode.');
if strcmp(mode,'max_decel') && strcmp(s.state,'BRAKE')
    % For this MATLAB plant only: dv=(u-v)/tau, clipped by a_max.
    % Cancel measured ground motion using bounded deceleration, rather than
    % letting a zero target produce an exponential tail. Never set state
    % velocity directly or exceed the existing command/acceleration limits.
    speed = norm(ground_velocity);
    if speed > eps
        a = min(p.a_max,speed/p.dt); % avoid reversal within the next model step
        target = x(3:4)-max(p.tau,p.dt)*a*ground_velocity/speed;
    end
end
if strcmp(s.state,'HOLD')
    target = target + sat_norm(p.safety.hold_gain*(s.hold_pos-x(1:2)),p.safety.hold_speed);
end
u_body = rot2d(psi)' * sat_norm(target,p.v_max);
end
