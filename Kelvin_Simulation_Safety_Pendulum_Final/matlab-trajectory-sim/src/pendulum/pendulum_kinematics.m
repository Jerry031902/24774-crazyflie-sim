function k = pendulum_kinematics(y,h)
R=pendulum_rotation(y(7:10));w=y(11:13);q=y(14:16);s=y(17:19);
k.rotation=R;k.anchor=y(1:3)+R*h.anchor_body;
k.anchor_velocity=y(4:6)+R*cross(w,h.anchor_body);
k.load=k.anchor+h.length*q;k.load_velocity=k.anchor_velocity+h.length*s;
k.yaw=atan2(R(2,1),R(1,1));k.roll=atan2(R(3,2),R(3,3));
k.pitch=asin(max(-1,min(1,-R(3,1))));
k.tilt_deg=acosd(max(-1,min(1,R(3,3))));
k.swing_deg=acosd(max(-1,min(1,-q(3))));
end
