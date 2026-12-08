function [u, info] = cbf_filter_scalar(data, x, psi, nominal, ground_velocity, now, p)
%CBF_FILTER  Direction-preserving discrete-time barrier speed projection.
% For each observed cone, h_i = g_i - T*C_i(v), with conservative cone
% support C_i. Enforce h_i(next) >= (1-gamma)*h_i using the exact unsaturated
% semi-implicit plant. This gives scalar linear inequalities in command speed.
% Input/acceleration bounds form an interval; projecting nominal speed onto
% it solves min 0.5*(s-s_nom)^2 without an Optimization Toolbox dependency.
% No map/obstacle geometry or future wind is read. Certificates are conditional
% on the held observation, constant inferred drift, and this MATLAB plant.
u = nominal;
info = struct('checked',false,'active',false,'feasible',true,'reason','', ...
    'scale',1,'h',nan(4,1),'next_h',nan(4,1),'residual',nan(4,1), ...
    'look',false(4,1),'T',NaN,'gamma',NaN,'speed_interval',[NaN NaN]);
validateattributes(p.safety.cbf.rate,{'numeric'},{'scalar','finite','positive'});
validateattributes(p.safety.cbf.tolerance,{'numeric'},{'scalar','finite','positive'});
tol = p.safety.cbf.tolerance;
probe = primary_monitor(data,x,psi,nominal,0,ground_velocity,now,p);
% Health and coverage remain the original monitor's responsibility. A speed
% reduction must not turn an unobserved direction into an accepted command.
if probe.trip && ~strcmp(probe.reason,'stopping_distance')
    info.feasible = false; info.reason = probe.reason; return
end
tau = max(p.tau,p.dt); beta = p.dt/tau;
drift = ground_velocity-x(3:4);
speed = norm(nominal);
% The navigation/hold command bounds and the current velocity define a
% forward-invariant speed ball for this convex-combination plant. Using the
% unrelated global 1 m/s limit at a 0.5 m/s cruise needlessly enlarges T.
command_bound = min(p.v_max,max([p.nav.v_cruise,p.nav.v_follow,p.safety.hold_speed,speed]));
V = max(command_bound,norm(x(3:4)))+norm(drift);
T = max(tau-p.dt,stopping_distance(V,p)/max(V,eps));
gamma = 1-exp(-p.safety.cbf.rate*p.dt);
info.checked = true; info.T = T; info.gamma = gamma;
if speed > eps, direction = rot2d(psi)*nominal/speed;
else, direction = [1;0]; end
upper = min(speed,p.v_max); lower = 0;
% Stay in the affine branch of the actual acceleration saturation. Command
% and current model velocities are in the v_max ball, so next velocity is too.
centre = direction'*x(3:4);
width2 = (p.a_max*tau)^2-norm(x(3:4))^2+centre^2;
if width2 < -tol
    info.feasible = false; info.reason = 'cbf_acceleration_infeasible'; return
end
width = sqrt(max(width2,0));
lower = max(lower,centre-width); upper = min(upper,centre+width);
base = (1-beta)*x(3:4)+drift;
axes = [1 0;0 1;-1 0;0 -1]*rot2d(data.frame.psi)';
half = p.ranger.fov/2;
sigma = p.ranger.noise+p.ranger.noise_rel*min(data.ranges,p.ranger.range_max);
offset = p.ranger.offset(:).*ones(4,1);
available = min(data.ranges,p.ranger.range_max) + ...
    offset*cos(half)-p.radius-p.safety.margin-p.safety.noise_sigma*sigma;
R = cell(4,1); gap = zeros(4,1); closing = zeros(4,1);
for i = 1:4
    n = axes(i,:); tangent = [-n(2),n(1)];
    % Rectangle enclosing the entire cone's unit directions. Its four corners
    % give a conservative finite support function; zero permits no closure.
    R{i} = [n+sin(half)*tangent;n-sin(half)*tangent; ...
        cos(half)*n+sin(half)*tangent;cos(half)*n-sin(half)*tangent;0 0];
    closing(i) = max(R{i}*ground_velocity);
    gap(i) = available(i)-max(R{i}*(x(1:2)-data.frame.pos));
    info.h(i) = gap(i)-T*closing(i);
    % Same negligible-motion convention as the existing supervisor. Only
    % cones approached by measured or proposed motion impose barriers.
    info.look(i) = max([closing(i);R{i}*(base+beta*upper*direction); ...
        R{i}*(speed*direction)]) > p.safety.approach_speed;
    if ~info.look(i), continue; end
    if info.h(i) < -tol
        info.feasible = false; info.reason = 'cbf_outside_set'; return
    end
    rhs = gamma*gap(i)+(1-gamma)*T*closing(i);
    A = (T+p.dt)*beta*(R{i}*direction);
    B = rhs-(T+p.dt)*(R{i}*base);
    positive = A > tol; negative = A < -tol; flat = ~(positive | negative);
    if any(B(flat) < -tol)
        info.feasible = false; info.reason = 'cbf_infeasible'; return
    end
    if any(positive), upper = min(upper,min(B(positive)./A(positive))); end
    if any(negative), lower = max(lower,max(B(negative)./A(negative))); end
end
info.speed_interval = [lower upper];
if upper < lower-tol || upper < -tol || lower > speed+tol
    info.feasible = false; info.reason = 'cbf_infeasible'; return
end
selected_speed = min(speed,max(0,upper));
u = selected_speed*(rot2d(psi)'*direction);
info.scale = selected_speed/max(speed,eps);
if speed < eps, info.scale = 1; end
info.active = norm(u-nominal) > 1e-8;
next_v = base+beta*selected_speed*direction;
for i = 1:4
    next_closing = max(R{i}*next_v);
    info.next_h(i) = gap(i)-(T+p.dt)*next_closing;
    info.residual(i) = info.next_h(i)-(1-gamma)*info.h(i);
end
if any(info.residual(info.look) < -10*tol)
    info.feasible = false; info.reason = 'cbf_numerical_failure'; u = nominal;
end
end
