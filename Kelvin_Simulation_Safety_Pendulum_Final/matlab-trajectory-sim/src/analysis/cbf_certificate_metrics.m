function result = cbf_certificate_metrics(L,p)
%CBF_CERTIFICATE_METRICS  Audit against actual next state and frozen observation.
% This is scoring only. No true environment geometry drives the controller.
% New/noisy packets can change the barrier set: comparisons intentionally use
% the same sample pose/range/cone on both sides of each one-step certificate.
N = numel(L.t)-1;
result = struct('certified_steps',0,'predicted_min',NaN,'actual_min',NaN, ...
    'predicted_violations',0,'actual_violations',0);
if N < 1, return; end
accepted = L.command_accepted(1:N) & L.cbf_checked(1:N) & L.cbf_feasible(1:N);
look = L.cbf_look(1:N,:) & repmat(accepted,1,4);
result.certified_steps = nnz(any(look,2));
predicted = L.cbf_residual(1:N,:);
actual = nan(N,4);
delta = L.x(2:N+1,1:2)-L.ranger_sample_pos(1:N,:);
v = L.ground_velocity(2:N+1,:);
half = p.ranger.fov/2;
for i = 1:4
    angle = L.ranger_sample_yaw(1:N)+(i-1)*pi/2;
    n = [cos(angle),sin(angle)]; tangent = [-sin(angle),cos(angle)];
    travel = support(delta,n,tangent,half);
    close = support(v,n,tangent,half);
    ranges = min(L.processed_ranges(1:N,i),p.ranger.range_max);
    sigma = p.ranger.noise+p.ranger.noise_rel*ranges;
    gap = ranges+p.ranger.offset(i)*cos(half)-p.radius-p.safety.margin- ...
        p.safety.noise_sigma*sigma-travel;
    actual(:,i) = gap-L.cbf_T(1:N).*close-(1-L.cbf_gamma(1:N)).*L.cbf_h(1:N,i);
end
if any(look,'all')
    result.predicted_min = min(predicted(look)); result.actual_min = min(actual(look));
    result.predicted_violations = nnz(predicted(look) < -1e-8);
    result.actual_violations = nnz(actual(look) < -1e-8);
end
end

function c = support(v,n,tangent,half)
along = sum(v.*n,2); across = sum(v.*tangent,2);
c = max(max(along,cos(half)*along)+sin(half)*abs(across),0);
end
