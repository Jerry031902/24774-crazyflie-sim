function [observed,bias] = pendulum_observation(y,t,h)
%PENDULUM_OBSERVATION Synthetic correlated estimator errors, not plant jumps.
% Evolving estimated position independently of estimated velocity represents
% estimator updates. Physical state always obeys p_dot=v. No error amplitude
% is claimed to be a real-world bound or identified sensor distribution.
observed=y;
direction=h.error_direction(:);direction=direction/norm(direction);
phase=2*pi*max(0,t)/h.error_period_s;
bias.position=h.error_position_amplitude*(1-cos(phase))/2*direction;
bias.velocity=h.error_velocity_amplitude*sin(phase)*direction;
observed(1:2)=y(1:2)+bias.position;
observed(4:5)=y(4:5)+bias.velocity;
end
