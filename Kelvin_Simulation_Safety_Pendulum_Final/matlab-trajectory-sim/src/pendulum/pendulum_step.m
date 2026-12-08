function [yn,d] = pendulum_step(y,wrench,h)
% RK4, fixed 1 ms actuator hold; project only numerical manifold drift.
dt=h.physics_dt;
[k1,d1]=pendulum_rhs(y,wrench,h);
[k2,d2]=pendulum_rhs(y+dt*k1/2,wrench,h);
[k3,d3]=pendulum_rhs(y+dt*k2/2,wrench,h);
[k4,d4]=pendulum_rhs(y+dt*k3,wrench,h);
yn=y+dt*(k1+2*k2+2*k3+k4)/6;
d=d1;d.minimum_stage_tension=min([d1.tension,d2.tension,d3.tension,d4.tension]);
d.raw_quaternion_error=abs(norm(yn(7:10))-1);
d.raw_length_error=h.length*abs(norm(yn(14:16))-1);
d.raw_tangent_error=abs(yn(14:16)'*yn(17:19));
yn(7:10)=yn(7:10)/norm(yn(7:10));
yn(14:16)=yn(14:16)/norm(yn(14:16));
yn(17:19)=yn(17:19)-yn(14:16)*(yn(14:16)'*yn(17:19));
end
