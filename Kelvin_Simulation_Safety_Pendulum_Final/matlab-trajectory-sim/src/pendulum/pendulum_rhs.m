function [dy,d] = pendulum_rhs(y,wrench,h)
%PENDULUM_RHS Offset-anchor coupled aircraft + spherical point-mass dynamics.
% T is solved from the second derivative of the cable-length constraint.
% Negative T is reported as outside the taut-cable domain, NEVER clamped
% into a pushing rod or silently simulated as a valid taut cable.
R=pendulum_rotation(y(7:10));w=y(11:13);q=y(14:16);s=y(17:19);
r=h.anchor_body;g=[0;0;-h.gravity];
a0=g+(R*[0;0;wrench(1)]+h.force_world)/h.mass;
alpha0=h.inertia\(wrench(2:4)+h.torque_body-cross(w,h.inertia*w));
a_anchor0=a0+R*(cross(alpha0,r)+cross(w,cross(w,r)));
if h.load_mass==0
    % Unloaded reference: no phantom cable force or pendulum collision object.
    quat=y(7:10);quatdot=.5*[-quat(2:4)'*w;quat(1)*w+cross(quat(2:4),w)];
    dy=[y(4:6);a0;quatdot;alpha0;zeros(6,1)];
    d=struct('tension',0,'acceleration',a0,'anchor_acceleration',a_anchor0, ...
        'load_acceleration',[NaN;NaN;NaN],'reaction_torque_body',zeros(3,1));return;
end
alpha_per_T=h.inertia\cross(r,R'*q);
anchor_per_T=q/h.mass+R*cross(alpha_per_T,r);
T=(q'*(g-a_anchor0)+h.length*(s'*s))/(1/h.load_mass+q'*anchor_per_T);
a=a0+T*q/h.mass;alpha=alpha0+T*alpha_per_T;
a_anchor=a_anchor0+T*anchor_per_T;
qdd=(g-a_anchor-q*(q'*(g-a_anchor)))/h.length-(s'*s)*q;
quat=y(7:10);quatdot=.5*[-quat(2:4)'*w;quat(1)*w+cross(quat(2:4),w)];
dy=[y(4:6);a;quatdot;alpha;s;qdd];
d.tension=T;d.acceleration=a;d.anchor_acceleration=a_anchor;
d.load_acceleration=g-T*q/h.load_mass;
d.reaction_torque_body=T*cross(r,R'*q);
end
