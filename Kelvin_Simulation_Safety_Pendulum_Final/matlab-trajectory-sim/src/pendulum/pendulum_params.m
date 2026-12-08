function h = pendulum_params()
%PENDULUM_PARAMS Assumed CF2.0-scale rigid bracket + single cable configuration.
% Aircraft with decks 31 g + rigid bracket 1 g; payload is separate, not
% double-counted in aircraft mass. Geometry is NOT a measured CF2.0 assembly.
h.mass_aircraft=0.031; h.mass_bracket=0.001; h.mass=h.mass_aircraft+h.mass_bracket;
h.load_mass=0.005; h.length=0.10; h.load_radius=0.01;
h.anchor_body=[0;0;-0.015]; h.body_radius=0.07; h.body_half_height=0.025;
h.cable_radius=0.0005; h.height=0.30; h.gravity=9.81;
% Existing repository inertia scale, mass-scaled; bracket parallel-axis term.
r=h.anchor_body;
h.inertia=diag([1.6572e-5 1.6656e-5 2.9262e-5])*(h.mass_aircraft/.030) ...
    +h.mass_bracket*((r'*r)*eye(3)-r*r');
h.physics_dt=0.001; h.warmup_s=0.5; h.post_goal_s=4;
h.trim_hover=true; % Initial integral state for already established loaded hover; no gain changes.
h.initial_tilt_deg=[0;0]; h.initial_qdot=[0;0;0];
h.max_tilt_deg=45; h.max_swing_deg=80;
h.force_world=[0;0;0]; h.torque_body=[0;0;0];
h.obstacle_height=2; h.ceiling=2;
% Estimator sensitivity ONLY: smooth time-correlated position/velocity bias.
% Amplitudes are assumptions informed by EKF inconsistency, not truth bounds.
h.error_position_amplitude=0; h.error_velocity_amplitude=0;
h.error_period_s=3; h.error_direction=[1;0];
h.geometry_note='Vertical polygon prisms; horizontal ranger approximation; no sensor occlusion.';
end
