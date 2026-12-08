function [u, info] = cbf_filter(data,x,psi,nominal,ground_velocity,now,p,previous_world)
%CBF_FILTER Research dispatcher; default supervision is unchanged.
if nargin<8,previous_world=[0;0];end
clock=tic;
if strcmp(p.safety.cbf.variant,'scalar')
    [u,info]=cbf_filter_scalar(data,x,psi,nominal,ground_velocity,now,p);
else
    [u,info]=cbf_filter_vector(data,x,psi,nominal,ground_velocity,now,p,previous_world);
end
info.solve_time_s=toc(clock);
if ~isfield(info,'stationary_mode'),info.stationary_mode=false;end
end
