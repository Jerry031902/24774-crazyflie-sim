function y = pendulum_initial_state(xy, yaw, h)
% State [COM p(3); COM v(3); quaternion wxyz(4); body omega(3); q(3); qdot(3)].
q=[tand(h.initial_tilt_deg(1));tand(h.initial_tilt_deg(2));-1];q=q/norm(q);
s=h.initial_qdot(:);s=s-q*(q'*s);
y=[xy(:);h.height;zeros(3,1);cos(yaw/2);0;0;sin(yaw/2);zeros(3,1);q;s];
end
