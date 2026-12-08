function write_native_pendulum_trace(L,path)
% Export scoring truth separately from native observations and commands.
Y=L.state;N=size(Y,1);P=zeros(N,3);V=P;swing=zeros(N,1);yaw=zeros(N,1);
for j=1:N
 k=pendulum_kinematics(Y(j,:)',L.params);P(j,:)=k.load';V(j,:)=k.load_velocity';swing(j)=k.swing_deg;yaw(j)=rad2deg(k.yaw);
end
if L.params.load_mass==0,P(:)=NaN;V(:)=NaN;swing(:)=NaN;end
names={'time_s','body_x_m','body_y_m','body_z_m','body_vx_m_s','body_vy_m_s','body_vz_m_s', ...
 'load_x_m','load_y_m','load_z_m','load_vx_m_s','load_vy_m_s','load_vz_m_s','swing_deg', ...
 'command_forward_m_s','command_left_m_s','command_yaw_rate_rad_s','body_gap_all_surfaces_m','load_gap_all_surfaces_m', ...
 'cable_gap_all_surfaces_m','ranger_age_s','body_gap_box_m','load_gap_box_m','cable_gap_box_m'};
t=array2table([L.t,Y(:,1:6),P,V,swing,L.command,L.clearance,L.range_age_s,L.obstacle_clearance],'VariableNames',names);
t.body_yaw_deg=yaw;t.recovery_state=L.recovery_state;t.phase=L.phase;
t.delivered_front_mm=L.raw_mm(:,1);t.delivered_left_mm=L.raw_mm(:,2);
t.delivered_back_mm=L.raw_mm(:,3);t.delivered_right_mm=L.raw_mm(:,4);
fields=L.control_alignment.manifest.native_fields;
for j=1:numel(fields),t.(['native_' fields{j}])=L.native(:,j);end
if isfield(L,'payload_required_distance_m'),t.payload_required_distance_m=L.payload_required_distance_m;end
writetable(t,path);
end
