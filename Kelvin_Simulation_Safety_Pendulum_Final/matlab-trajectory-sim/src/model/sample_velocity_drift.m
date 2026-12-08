function drift = sample_velocity_drift(times, p)
%SAMPLE_VELOCITY_DRIFT Experiment-only, piecewise-linear world velocity drift.
% Optional p.velocity_drift_profile has rows [time_s world_vx world_vy].
% It is zero outside the profile. Endpoints must be zero to avoid jumps.
% This is a kinematic disturbance, NOT an aerodynamic force or airspeed.
% The schedule is used by the plant only, never passed to the controller.
drift = zeros(numel(times),2);
if ~isfield(p,'velocity_drift_profile') || isempty(p.velocity_drift_profile), return; end
profile = p.velocity_drift_profile;
if ~isnumeric(profile) || ~isreal(profile) || size(profile,2)~=3 || ...
        size(profile,1)<2 || any(~isfinite(profile(:))) || ...
        any(profile(:,1)<0) || any(diff(profile(:,1))<=0) || ...
        any(profile(1,2:3)~=0) || any(profile(end,2:3)~=0)
    error('sample_velocity_drift:invalidProfile', ...
        'Use increasing nonnegative times and finite [time vx vy] rows with zero endpoint velocities.');
end
drift = interp1(profile(:,1),profile(:,2:3),times(:),'linear',0);
end
