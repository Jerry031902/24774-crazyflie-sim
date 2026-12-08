function h=native_pendulum_params(manifest)
% Common effective body mass/inertia match the unloaded Isaac nominal model.
% Mount/deck mass is absorbed in this equivalent body, not separately added.
h=pendulum_params();h.mass_aircraft=manifest.model.mass_kg;h.mass_bracket=0;
h.mass=manifest.model.mass_kg;h.inertia=diag(manifest.model.inertia_kgm2);
h.physics_dt=manifest.model.physics_dt_s;h.obstacle_height=.6;
h.post_goal_s=3; % Same post-arrival observation as the native Isaac runner.
h.mass_note='Equivalent 30g Isaac body including assumed mount/decks; not a new hardware mass measurement.';
h.profile='native-v5-47-17';h.estimator_note='Truth feedback or explicitly declared sensitivity bias, not stock EKF.';
end
