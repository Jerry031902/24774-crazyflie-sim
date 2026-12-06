function [u_body, yaw_rate, nav] = navigator_step(nav, x, psi, ranges, t, p, frame)
%NAVIGATOR_STEP  GO_TO_GOAL / AVOID state machine using WedgeBug sweeps.
%   [u_body, yaw_rate, nav] = NAVIGATOR_STEP(nav, x, psi, ranges, t, p)
%   takes the state x = [px; py; vx; vy], the yaw psi and the ranger
%   readings [front; left; back; right], and returns the body-frame
%   velocity command [forward; left] and a yaw-rate command. A reading of
%   Inf is no return; NaN is an invalid reading, unknown: never counted as
%   free space or as an obstacle, and the drone does not fly toward it.
%
%   Every rule that compares a reading with a distance uses hysteresis: it
%   switches on at its threshold and back only once the reading is
%   p.nav.hysteresis past it (nav.near, updated every tick).
%
%   GO_TO_GOAL  Turn on the spot to face the current target, then fly
%               straight at it nose first. An obstacle ahead and short of
%               the target: slow down, stop p.nav.d_sweep from it and
%               switch to AVOID with a sweep. A side ranger reading below
%               p.nav.d_side (a wall closing in at a shallow angle):
%               switch to AVOID wall-following.
%   AVOID       WedgeBug:
%     sweep     Hover (speed under p.nav.v_turn for p.nav.sweep_settle), then
%               yaw the front ranger across +/- p.nav.sweep_half
%               (45 deg) about the blocked heading, recording the range
%               at each angle: the wedge.
%     decide    On each side, walk out from the middle of the wedge to
%               where the obstacle's outline ends (the range jumps by more
%               than p.nav.edge_jump, or there is no return). A side costs
%               |drone -> edge| + |edge -> target|. The first sweep of an
%               episode picks the cheaper side and the drone keeps it, so
%               it cannot dither between the two.
%     pass      If that edge was inside the wedge, fly nose first to a
%               point p.nav.pass_margin outside it, then head for the
%               target again. Blocked on the way: sweep again from there.
%     follow    If the obstacle runs on past the wedge on that side,
%               follow it instead, wall on the right when going round the
%               left and vice versa, moving only along body axes, until the
%               drone is closer to the target than the hit point and the
%               way toward it is clear.
%   An episode lasts from first contact until the drone is closer to the
%   target than where that contact happened, so each new episode starts
%   closer than the last. Coming back to an earlier sweep spot, or to where
%   wall-following began, without getting closer means the target is
%   unreachable: it is recorded and skipped. Within p.nav.wp_tol of a
%   target, move on to the next; after the last the mode is DONE.
%
%   The drone brakes below p.nav.v_turn before changing direction and only
%   yaws while stopped (or slightly, flying nose first), so the rangers
%   always face the way it moves.

if nargin >= 7
    nav.ranger_frame = frame;
end
pos   = x(1:2);
speed = norm(x(3:4));
moved = norm(pos - nav.last_pos);
nav.last_pos = pos;
nav = update_near(nav, ranges, p);
if nav.episode
    nav.ep_travel = nav.ep_travel + moved;
    % Track how far the drone has circled round the target. More than
    % p.nav.max_winding without getting closer means it is walled in.
    d = pos - nav.targets(nav.wp,:)';
    bearing = atan2(d(2), d(1));
    nav.winding = nav.winding + wrap_to_pi(bearing - nav.last_bearing);
    nav.last_bearing = bearing;
    if abs(nav.winding) > p.nav.max_winding
        nav = log_event(nav, t, 'unreachable', pos);
        nav.unreachable(end+1) = nav.wp;
        nav = next_target(nav);
    end
end

if ~strcmp(nav.mode, 'DONE') && norm(nav.targets(nav.wp,:)' - pos) < p.nav.wp_tol
    nav = log_event(nav, t, 'reached', pos);
    nav = next_target(nav);
end

% A mode or phase switch is handled within the same tick: the new one then
% computes the command.
cmd = command(nav.exec_dir, 0, 0);
for pass_no = 1:4
    if strcmp(nav.mode, 'DONE')
        u_body = [0; 0];
        yaw_rate = 0;
        return
    end
    if strcmp(nav.mode, 'GO_TO_GOAL')
        [cmd, nav, switched] = go_to_goal(nav, pos, psi, speed, ranges, t, p);
    else
        [cmd, nav, switched] = avoid(nav, pos, psi, speed, ranges, moved, t, p);
    end
    if ~switched
        break
    end
end

% Fly the command, braking first if it changes direction.
if cmd.dir == 0
    u_body = cmd.u;
    yaw_rate = cmd.yaw_rate;
    nav.exec_dir = 0;
    return
end
if cmd.dir ~= nav.exec_dir
    if speed > p.nav.v_turn
        u_body = [0; 0];
        yaw_rate = 0;
        return
    end
    nav.exec_dir = cmd.dir;
end
D = dirs();
u_body = cmd.speed * D(cmd.dir, :)';
yaw_rate = cmd.yaw_rate;
end

% =========================================================================
function [cmd, nav, switched] = go_to_goal(nav, pos, psi, speed, ranges, t, p)
switched = false;
target = nav.targets(nav.wp,:)';
if nav.episode && norm(target - pos) < nav.hit_dist - p.nav.leave_margin
    nav = end_episode(nav);   % past the obstacle: the next one is a fresh start
end

[cmd, nav, event] = fly_to(nav, pos, psi, speed, ranges, target, p.nav.d_sweep, 'sweep', p);
switch event
    case 'blocked'
        nav = start_avoid(nav, pos, t);
        nav = start_sweep(nav, psi);
        switched = true;
    case 'side_left'
        nav = start_avoid(nav, pos, t);
        nav = start_follow(nav, psi, +1);
        switched = true;
    case 'side_right'
        nav = start_avoid(nav, pos, t);
        nav = start_follow(nav, psi, -1);
        switched = true;
end
end

function [cmd, nav, event] = fly_to(nav, pos, psi, speed, ranges, point, d_block, block_rule, p)
% Face point, then fly straight at it nose first. event reports what
% stopped the drone: 'blocked' (an obstacle ahead and short of the point,
% now within d_block, latched as nav.near.(block_rule), where the drone
% comes to rest), 'side_left' / 'side_right' (a side ranger below d_side),
% or '' (nothing).
event = '';
d = point - pos;
dist = norm(d);

if dist <= p.nav.yaw_free_radius && ~isfield(nav, 'ranger_frame') && (~isfield(p,'safety') || ~p.safety.enabled)
    % The last few centimetres: slide straight onto the point, no turning.
    cmd = command(0, 0, 0);
    cmd.u = min(p.nav.v_cruise, p.nav.k_stop * dist) * (rot2d(psi)' * d) / dist;
    return
end

err = wrap_to_pi(atan2(d(2), d(1)) - psi);
if abs(err) > p.nav.yaw_tol
    nav.facing = false;
elseif abs(err) < deg2rad(2)
    nav.facing = true;
end
if ~nav.facing
    % Not facing the point: stop, then turn on the spot until lined up.
    cmd = command(1, 0, (speed < p.nav.v_turn) * yaw_command(err, p));
    return
end
if isfield(nav, 'ranger_frame') && abs(wrap_to_pi(nav.ranger_frame.psi - psi)) > deg2rad(5)
    % Lined up, but the latest frame was measured at another heading: a frame
    % is 0.1-0.2 s old, and the yaw can still be swinging after a turn. A
    % reading of an obstacle just turned away from would block a clear way
    % (and the sweep, finding it clear, hands straight back). Hold, nose on
    % the point, until a frame measured at this heading.
    cmd = command(1, 0, yaw_command(err, p));
    return
end

front = ranges(1);
known = ~isnan(front);
short_of_point = known && front - p.nav.d_wall < dist - 0.02;
if short_of_point && nav.near.(block_rule)(1)
    event = 'blocked';
    cmd = command(1, 0, 0);
    return
end
if nav.near.side(2)
    event = 'side_left';
    cmd = command(1, 0, 0);
    return
end
if nav.near.side(4)
    event = 'side_right';
    cmd = command(1, 0, 0);
    return
end
if ~known
    cmd = command(1, 0, yaw_command(err, p));   % unknown ahead: wait for a reading
    return
end

stop_at = p.nav.d_wall;
if short_of_point
    stop_at = d_block;         % come to rest where the drone will stop and look
end
speed_cmd = min([p.nav.v_cruise, p.nav.k_stop * dist, p.nav.k_stop * max(front - stop_at, 0), ...
                 side_speed(ranges([2 4]), p)]);
cmd = command(1, speed_cmd, yaw_command(err, p));   % keep the nose on the point
end

% =========================================================================
function [cmd, nav, switched] = avoid(nav, pos, psi, speed, ranges, moved, t, p)
switch nav.phase
    case 'sweep'
        [cmd, nav, switched] = sweep(nav, pos, psi, speed, ranges, t, p);
    case 'pass'
        [cmd, nav, switched] = pass_edge(nav, pos, psi, speed, ranges, t, p);
    otherwise
        [cmd, nav, switched] = follow(nav, pos, psi, speed, ranges, moved, t, p);
end
end

% ----- sweep: hover and scan the wedge -------------------------------------
function [cmd, nav, switched] = sweep(nav, pos, psi, speed, ranges, t, p)
switched = false;
half = p.nav.sweep_half;
cmd = command(nav.exec_dir, 0, 0);

switch nav.sweep_stage
    case 'stop'
        % Hover first, and stay still: the wedge is drawn from one point,
        % where the sweep ends. The speed first reads under v_turn while the
        % drone is still braking, so wait until it has stayed under v_turn
        % for sweep_settle.
        if speed >= p.nav.v_turn
            nav.still_since = NaN;
            return
        end
        if isnan(nav.still_since)
            nav.still_since = t;
        end
        if t - nav.still_since < p.nav.sweep_settle
            return
        end
        % Back at an earlier sweep spot of this episode without having got
        % closer, or swept too often: the target cannot be reached.
        if ~isempty(nav.sweep_spots)
            again = vecnorm(nav.sweep_spots(:,1:2) - pos', 2, 2) < 2 * p.nav.loop_tol & ...
                    nav.ep_travel - nav.sweep_spots(:,3) > p.nav.loop_min_travel;
            if any(again) || size(nav.sweep_spots, 1) >= p.nav.max_sweeps
                [nav, switched] = give_up(nav, pos, t);
                return
            end
        end
        nav.sweep_stage = 'to_start';
        nav.sweep_anchor = pos;

    case 'to_start'                         % turn to the right end of the wedge, gently
        err = wrap_to_pi(nav.sweep_center - half - psi);
        cmd = sweep_command(nav, pos, psi, sweep_turn(err, p), p);
        if abs(err) < deg2rad(1)
            if isfield(nav,'ranger_frame')
                nav.sweep_stage = 'settle';
            else
                nav.sweep_stage = 'scan';
            end
            nav.scan = struct('t', [], 'ang', [], 'rng', []);
            nav.scan_seq = 0;
        end

    case 'settle'
        % Await a measurement actually taken at the start heading. Delivery
        % time/current yaw must not be mistaken for measurement time/yaw.
        err = wrap_to_pi(nav.sweep_center-half-psi);
        cmd = sweep_command(nav, pos, psi, sweep_turn(err, p), p);
        if abs(wrap_to_pi(nav.ranger_frame.psi-(nav.sweep_center-half))) < deg2rad(1)
            nav.sweep_stage = 'scan';
        end

    case 'scan'
        % Sweep to the left end. Log the front, left and right rangers: the
        % sides sit 90 deg off the nose, so this +/-45 deg sweep sees
        % -135..+135 deg around the blocked heading.
        sample_yaw = psi;
        if isfield(nav,'ranger_frame')
            f = nav.ranger_frame;
            sample_yaw = f.psi;
            if f.seq > nav.scan_seq && ...
                    abs(wrap_to_pi(sample_yaw-nav.sweep_center)) <= half+deg2rad(1)
                nav.scan.t(end+1:end+3) = f.sample_time;
                nav.scan.ang(end+1:end+3) = sample_yaw+[0,pi/2,-pi/2];
                nav.scan.rng(end+1:end+3) = f.ranges([1 2 4])';
                nav.scan_seq = f.seq;
            end
        else
            nav.scan.t(end+1:end+3)   = t;
            nav.scan.ang(end+1:end+3) = psi + [0, pi/2, -pi/2];
            nav.scan.rng(end+1:end+3) = ranges([1 2 4])';
        end
        if wrap_to_pi(psi - (nav.sweep_center - half)) < 2 * half - 1e-3
            cmd = sweep_command(nav, pos, psi, p.nav.sweep_rate, p);
            return
        end
        if isfield(nav,'ranger_frame') && ...
                wrap_to_pi(sample_yaw-(nav.sweep_center+half)) < -deg2rad(1)
            cmd = sweep_command(nav, pos, psi, 0, p);
            return  % finish receiving the stationary end-of-sweep measurement
        end
        [nav, switched] = decide(nav, pos, t, p);
end
end

function [nav, switched] = decide(nav, pos, t, p)
% Turn the wedge into a way round the obstacle.
switched = true;
target = nav.targets(nav.wp,:)';
w = read_wedge(nav.scan, pos, target, nav.sweep_center, p);

if ~w.blocked
    nav.mode = 'GO_TO_GOAL';                % nothing in the way after all
    nav.facing = false;
    return
end
if nav.side == 0
    [~, i] = min(w.cost);
    nav.side = 3 - 2 * i;                   % +1 = round the left, -1 = round the right
end
i = (3 - nav.side) / 2;                     % row of w.edge for that side

pass_pt = [NaN; NaN];
if w.seen(i)
    pass_pt = choose_pass_point(w.edge(i,:)', pos, target, nav.side, w.outline, nav.scan, p);
end
nav.sweeps(end+1) = struct('t', nav.scan.t, 'ang', nav.scan.ang, 'rng', nav.scan.rng, ...
    'pos', pos', 'center', nav.sweep_center, 'edge', w.edge, 'seen', w.seen, ...
    'cost', w.cost, 'side', nav.side, 'pass', pass_pt');
nav.sweep_spots(end+1,:) = [pos' nav.ep_travel];

if w.seen(i)
    nav.subgoal = pass_pt;
    nav.phase = 'pass';
    nav.facing = false;
else
    % Round the left = wall on the right. Square up from the heading the
    % sweep looked along, not from where the sweep ended.
    nav = start_follow(nav, nav.sweep_center, -nav.side);
end
end

function P = choose_pass_point(E, pos, target, side, outline, scan, p)
% Where to fly to get round the edge E. Start pass_margin out from it,
% square to the line of sight and away from the obstacle, then keep moving
% out until the next leg, from the pass point straight to the target,
% stays tangent_clearance from the obstacle outline the sweep saw. Only
% move out through space the sweep saw as empty.
ray = (E - pos) / norm(E - pos);
out = side * [-ray(2); ray(1)];
P = E + p.nav.pass_margin * out;
for s = p.nav.pass_margin:0.05:p.nav.pass_max
    Q = E + s * out;
    if ~seen_free(Q, pos, scan, p)
        break                                % beyond what the sweep can vouch for
    end
    P = Q;
    if min(segment_distance(outline, P, target)) >= p.nav.tangent_clearance
        break                                % the next leg clears the obstacle
    end
end
end

function ok = seen_free(Q, pos, scan, p)
% A reading r means nothing lies within r anywhere in that ranger's cone,
% so Q, and the straight line from the sweep spot to it, is clear if some
% reading whose cone covers Q's direction reaches d_wall past it.
v  = Q - pos;
on = abs(wrap_to_pi(atan2(v(2), v(1)) - scan.ang)) <= p.ranger.fov / 2 & ~isnan(scan.rng);
r  = min(scan.rng(on), p.ranger.range_max);
ok = any(norm(v) <= r - p.nav.d_wall);
end

function d = segment_distance(pts, a, b)
% Distance from each row of pts to the segment a-b.
ab = (b - a)';
s  = min(max(((pts - a') * ab') / (ab * ab'), 0), 1);
d  = vecnorm(pts - (a' + s .* ab), 2, 2);
end

function w = read_wedge(scan, pos, target, center, p)
% Edges of the obstacle in a sweep, one per side (row 1 left, row 2 right).
% Walk out from the middle of the scan; an edge is the last point of the
% outline before the range jumps up by more than edge_jump or returns
% nothing. If the outline runs to the end of the scan, the edge is unseen
% and its last point stands in for it.
%
% A ranger reports the nearest hit anywhere in its cone, so while the
% outline continues the reading comes from the cone ray nearest the
% middle. Points are placed on that ray, half a cone inward, which puts
% an edge on the obstacle's corner rather than half a cone past it.
%
% Unknown (NaN) readings are left out: they are no evidence either way,
% and if every reading straight ahead is unknown, the way is blocked.
%
% Also returned: w.outline, the obstacle's points between its two edges.
[rel, order] = sort(wrap_to_pi(scan.ang - center));
r = scan.rng(order);
known = ~isnan(r);
ahead = abs(rel) <= deg2rad(10);
unknown_ahead = any(ahead) && ~any(ahead & known);
rel = rel(known);
r   = r(known);
core = find(abs(rel) <= deg2rad(10));
[r_core, k] = min(r(core));
w.blocked = unknown_ahead || (~isempty(core) && r_core <= p.nav.d_sweep + 0.3);
w.edge    = nan(2, 2);
w.seen    = false(1, 2);
w.cost    = inf(1, 2);
w.outline = zeros(0, 2);
if ~w.blocked || unknown_ahead
    return
end
c = core(k);
h = p.ranger.fov / 2;
ends = [c c];
for i = 1:2
    step = 3 - 2 * i;                       % +1 walks left (increasing angle), -1 right
    j = c;
    while true
        jn = j + step;
        if jn < 1 || jn > numel(r)
            break                           % reached the end of the scan
        end
        if isinf(r(jn)) || r(jn) - r(j) > p.nav.edge_jump
            w.seen(i) = true;
            break
        end
        j = jn;
    end
    ends(i) = j;
    th = center + rel(j) - step * h;
    E = pos + r(j) * [cos(th); sin(th)];
    w.edge(i,:) = E';
    w.cost(i) = norm(E - pos) + norm(target - E);
end

idx = (1:numel(r))';
on  = idx >= ends(2) & idx <= ends(1) & isfinite(r(:));
th  = center + reshape(rel(on), [], 1) - sign(idx(on) - c) * h;   % half a cone inward, as for the edges
w.outline = pos' + reshape(r(on), [], 1) .* [cos(th) sin(th)];
end

% ----- pass: fly to the point outside the chosen edge -----------------------
function [cmd, nav, switched] = pass_edge(nav, pos, psi, speed, ranges, t, p)
switched = false;
if norm(nav.subgoal - pos) < p.nav.wp_tol + 0.05
    nav.mode = 'GO_TO_GOAL';                % round the edge: head for the target
    nav.subgoal = [NaN; NaN];
    nav.facing = false;
    cmd = command(nav.exec_dir, 0, 0);
    switched = true;
    return
end
% Only something close ahead counts: the corner being rounded sits just
% beside this path and shows in the front cone from further out.
[cmd, nav, event] = fly_to(nav, pos, psi, speed, ranges, nav.subgoal, p.nav.d_detect, 'detect', p);
switch event
    case 'blocked'
        nav = start_sweep(nav, psi);        % more of the obstacle: look again from here
        switched = true;
    case 'side_left'
        nav = start_follow(nav, psi, +1);
        switched = true;
    case 'side_right'
        nav = start_follow(nav, psi, -1);
        switched = true;
end
end

% ----- follow: wall-following with the wall on side 'hand' -----------------
function [cmd, nav, switched] = follow(nav, pos, psi, speed, ranges, moved, t, p)
switched = false;
hold_rate = yaw_command(wrap_to_pi(nav.psi_hold - psi), p);

if strcmp(nav.phase, 'align')
    squared = abs(wrap_to_pi(nav.psi_hold - psi)) < deg2rad(0.5);
    if ~(squared && speed < p.nav.v_turn)
        % Stop, then turn on the spot to the nearest room axis.
        cmd = command(nav.exec_dir, 0, (speed < p.nav.v_turn) * hold_rate);
        return
    end
    if isfield(nav, 'ranger_frame') && abs(wrap_to_pi(nav.ranger_frame.psi - nav.psi_hold)) > deg2rad(1)
        % Squared up, but the latest frame was measured during the turn
        % (0.1-0.2 s ago, usually 2-10 deg off). A side ranger that far off can
        % still see the corner just passed; heading for it slides the drone
        % sideways behind the obstacle, with nothing in the ranger it flies
        % along. Hold until a frame measured squared up.
        cmd = command(nav.exec_dir, 0, hold_rate);
        return
    end
    % Head for the obstacle along whichever of front, left, right sees it
    % nearest (unknown readings skipped); the following rules take it from there.
    sides = [1 2 4];
    [~, i] = min(ranges(sides));
    nav.travel_dir = sides(i);
    nav.glimpse = ~nav.near.align(sides(i));   % nothing near once squared up: fly on ahead
    if nav.glimpse
        nav.travel_dir = 1;
    end
    nav.phase = 'follow';
    nav.since_turn = 0;
end

k = nav.travel_dir;
flying = nav.exec_dir == k;               % false while braking for a turn
if flying
    nav.since_turn = nav.since_turn + moved;
    if nav.following
        nav.travel = nav.travel + moved;
    end
end

% Exit: closer to the target than the hit point, and (TangentBug's rule)
% the free space seen toward the target reaches closer to it than any
% point of the wall followed so far. The second part keeps the drone from
% leaving inside a pocket whose back wall stands between it and the target.
% Only readings within d_open are points of the wall being followed; a
% longer one is something further off (another obstacle, the room), and
% counting it can make the rule impossible to meet, so the drone circles.
% Finally, GO_TO_GOAL would switch straight back to wall-following if a
% side ranger read under d_side once facing the target: while something
% that close lies beside the way to the target, keep following.
target = nav.targets(nav.wp, :)';
rel = rot2d(psi)' * (target - pos);
D = dirs();
for s = unique([k, toward(k, nav.hand)])     % front and wall-side readings are wall points
    if isfinite(ranges(s)) && nav.near.open(s)
        wall_pt = pos + rot2d(psi) * D(s,:)' * ranges(s);
        nav.d_followed = min(nav.d_followed, norm(target - wall_pt));
    end
end
reach = max(norm(rel) - free_toward(rel, ranges, p), 0);
ang = acos(min(max(D * (rel / norm(rel)), -1), 1));   % each ranger's axis to the target direction
beside = nav.near.side(:) & ang > pi/4 & ang < 3*pi/4;
if nav.following && norm(rel) < nav.hit_dist - p.nav.leave_margin && ...
        reach < nav.d_followed - p.nav.leave_margin && ~any(beside)
    nav = log_event(nav, t, 'leave', pos);
    nav = end_episode(nav);
    nav.mode = 'GO_TO_GOAL';
    nav.facing = false;
    cmd = command(k, 0, 0);
    switched = true;
    return
end

% Full loop around the obstacle without an exit: the target is unreachable
if nav.following && nav.travel > p.nav.loop_min_travel && norm(pos - nav.loop_point) < p.nav.loop_tol
    [nav, switched] = give_up(nav, pos, t);
    cmd = command(k, 0, 0);
    return
end

% Nothing blocked the way in after squaring up: a false alarm, carry on.
% And when squaring up found nothing near at all (only a corner had been
% glimpsed to the side), whatever then comes up ahead is not what was
% glimpsed: an obstacle met head-on. Hand it to GO_TO_GOAL, which stops and
% sweeps for the shorter way round; turning away from the side of the
% glimpse, as wall-following would, can be the long way.
if ~nav.following && ((flying && nav.since_turn > p.nav.d_detect + p.nav.corner_margin) || ...
                      (nav.glimpse && nav.near.detect(k)))
    nav.mode = 'GO_TO_GOAL';
    nav.facing = false;
    cmd = command(k, 0, 0);
    switched = true;
    return
end

% Wall-following rules, only while actually flying the travel direction
% (not while braking for a turn just decided).
front_s = k;                              % ranger ahead, and on the wall side
wall_s  = toward(k, nav.hand);
if flying && strcmp(nav.phase, 'follow')
    nav = fit_wall(nav, pos, ranges, k, wall_s, p);
end
if flying
    if nav.near.open(wall_s)
        nav.wall_seen = true;
    end
    if nav.near.wall(front_s) || nav.near.close(wall_s)
        nav = turn(nav, away(k, nav.hand), pos, true);     % blocked ahead, or too close to the wall
    elseif strcmp(nav.phase, 'follow')
        if nav.wall_seen && ~nav.near.open(wall_s)
            nav.phase = 'overshoot';                        % the wall has ended
            nav.overshoot_left = p.nav.corner_margin;
        elseif nav.following && ~nav.wall_seen && ...
                nav.since_turn > 2 * (p.nav.d_wall + p.nav.corner_margin)
            nav = turn(nav, toward(k, nav.hand), pos, false);  % no wall came back: wrap again
        end
    else
        nav.overshoot_left = nav.overshoot_left - moved;
        if nav.overshoot_left <= 0.02
            nav = turn(nav, toward(k, nav.hand), pos, false);  % clear of the corner: turn back toward the wall
        end
    end
end

k = nav.travel_dir;
speed_cmd = 0;                             % unknown ahead: wait for a reading
if ~isnan(ranges(k))
    speed_cmd = min([p.nav.v_follow, p.nav.k_stop * max(ranges(k) - p.nav.d_wall, 0), ...
                     max(side_speed(ranges(away(k, nav.hand)), p), p.nav.v_turn)]);
end
if strcmp(nav.phase, 'overshoot')
    speed_cmd = min(speed_cmd, p.nav.k_stop * max(nav.overshoot_left, 0));
end
cmd = command(k, speed_cmd, hold_rate);
end

function v = side_speed(readings, p)
% Speed limit passing close to side obstacles: k_stop times the nearest
% reading's distance past d_close. Unknown (NaN) readings set no limit.
known = readings(~isnan(readings));
if isempty(known)
    v = inf;
else
    v = p.nav.k_stop * max(min(known) - p.nav.d_close, 0);
end
end

function nav = fit_wall(nav, pos, ranges, k, wall_s, p)
% Turn psi_hold parallel to the wall, from successive wall-side readings.
% Each new ranger frame gives a wall point in the world frame (the reading
% along the wall-side ranger at the yaw it was taken at). Once the drone has
% moved wall_fit_travel along the wall, the line between two points is the
% wall's direction: psi_hold turns wall_fit_gain of the way to flying
% parallel to it, unless that is more than wall_fit_max away.
if ~isfield(nav, 'ranger_frame') || nav.ranger_frame.seq == nav.fit_seq
    return
end
nav.fit_seq = nav.ranger_frame.seq;
r = ranges(wall_s);
if ~(isfinite(r) && nav.near.open(wall_s))
    nav.fit_dir = 0;                        % no wall beside, or no reading of it
    return
end
D = dirs();
point = pos + rot2d(nav.ranger_frame.psi) * D(wall_s,:)' * r;
if nav.fit_dir ~= k
    nav.fit_dir = k;
else
    if norm(pos - nav.fit_anchor(3:4)') < p.nav.wall_fit_travel
        return
    end
    w = point - nav.fit_anchor(1:2)';
    hold_yaw = atan2(w(2), w(1)) - atan2(D(k,2), D(k,1));   % travel_dir along the wall
    err = wrap_to_pi(hold_yaw - nav.psi_hold);
    if abs(err) <= p.nav.wall_fit_max
        nav.psi_hold = wrap_to_pi(nav.psi_hold + p.nav.wall_fit_gain * err);
    end
end
nav.fit_anchor = [point' pos'];
end

function free = free_toward(rel, ranges, p)
% How far the drone can see it could fly toward the target (rel, body
% frame) before keeping d_wall from an obstacle. A ranger only reports the
% nearest hit somewhere in its cone, so take the cone ray closest to the
% target direction, at angle a: a wall square to that ray at range r is
% r/cos(a) away along the target direction. Rangers whose whole cone faces
% away are ignored; no return counts as free out to the ranger's range,
% while an unknown (NaN) reading vouches for no free space at all.
dist = norm(rel);
ang  = acos(min(max(dirs() * (rel / dist), -1), 1));   % sensor axis to target direction
a    = max(ang - p.ranger.fov / 2, 0);
look = a < deg2rad(80);
r    = min(ranges(look), p.ranger.range_max);
free = max(min(r ./ cos(a(look))) - p.nav.d_wall, 0);
if any(isnan(ranges(look)))
    free = 0;
elseif all(isinf(ranges(look)))
    free = inf;
end
end

function nav = update_near(nav, ranges, p)
% Latch each reading against each rule's threshold, with hysteresis: a
% reading turns near on reaching the threshold and back only once it is
% p.nav.hysteresis past it. Unknown (NaN) readings change nothing.
rules  = {'side', 'sweep', 'detect', 'wall', 'close', 'open', 'align'};
thresh = [p.nav.d_side, p.nav.d_sweep + 0.02, p.nav.d_detect + 0.02, p.nav.d_wall + 0.02, ...
          p.nav.d_close, p.nav.d_open, p.nav.d_detect + p.nav.corner_margin];
strict = [true false false false true false false];    % < rather than <=
for i = 1:numel(rules)
    near = nav.near.(rules{i});
    for s = 1:4
        r = ranges(s);
        if isnan(r)
            continue
        end
        if near(s)
            near(s) = ~(r > thresh(i) + p.nav.hysteresis);
        elseif strict(i)
            near(s) = r < thresh(i);
        else
            near(s) = r <= thresh(i);
        end
    end
    nav.near.(rules{i}) = near;
end
end

% =========================================================================
function nav = start_avoid(nav, pos, t)
nav.mode = 'AVOID';
if ~nav.episode                      % first contact: this is the hit point
    nav.episode     = true;
    nav.hit_point   = pos;
    nav.hit_dist    = norm(nav.targets(nav.wp,:)' - pos);
    nav.side        = 0;
    nav.ep_travel   = 0;
    nav.sweep_spots = zeros(0, 3);
    d = pos - nav.targets(nav.wp,:)';
    nav.last_bearing = atan2(d(2), d(1));
    nav.winding     = 0;
    nav = log_event(nav, t, 'hit', pos);
end
end

function nav = start_sweep(nav, psi)
nav.phase        = 'sweep';
nav.sweep_stage  = 'stop';
nav.sweep_center = psi;
nav.still_since  = NaN;
end

function nav = start_follow(nav, psi, hand)
nav.phase      = 'align';
nav.hand       = hand;
nav.psi_hold   = round(psi / (pi/2)) * (pi/2);   % nearest room axis, until fitted
nav.fit_dir    = 0;
nav.d_followed = inf;
nav.following  = false;
nav.wall_seen  = false;
nav.glimpse    = false;
nav.since_turn = 0;
nav.travel     = 0;
end

function nav = turn(nav, new_dir, pos, wall_seen)
nav.travel_dir = new_dir;
nav.phase      = 'follow';
nav.wall_seen  = wall_seen;
nav.since_turn = 0;
if ~nav.following                     % first turn: the wall is now beside the drone
    nav.following  = true;
    nav.loop_point = pos;
    nav.travel     = 0;
end
end

function [nav, switched] = give_up(nav, pos, t)
nav = log_event(nav, t, 'unreachable', pos);
nav.unreachable(end+1) = nav.wp;
nav = next_target(nav);
switched = true;
end

function nav = end_episode(nav)
nav.episode   = false;
nav.side      = 0;
nav.subgoal   = [NaN; NaN];
nav.hit_point = [NaN; NaN];
nav.hit_dist  = Inf;
end

function nav = next_target(nav)
nav = end_episode(nav);
nav.following = false;
nav.facing    = false;
nav.phase     = '';
if nav.wp < size(nav.targets, 1)
    nav.wp   = nav.wp + 1;
    nav.mode = 'GO_TO_GOAL';
else
    nav.mode = 'DONE';
end
end

function nav = log_event(nav, t, type, pos)
nav.events(end+1) = struct('t', t, 'type', type, 'pos', pos', 'wp', nav.wp);
end

% =========================================================================
function cmd = command(dir, speed, yaw_rate)
cmd = struct('dir', dir, 'speed', speed, 'yaw_rate', yaw_rate, 'u', [0; 0]);
end

function r = yaw_command(err, p)
r = min(max(p.nav.k_yaw * err, -p.yaw_rate_max), p.yaw_rate_max);
end

function r = sweep_turn(err, p)
% Yaw rate turning to the start of a sweep: no faster than sweep_turn_rate.
% The full-rate turn (k_yaw x 45 deg = 180 deg/s) is a jerk that the hover
% has to recover from just as the scan starts.
r = min(max(yaw_command(err, p), -p.nav.sweep_turn_rate), p.nav.sweep_turn_rate);
end

function cmd = sweep_command(nav, pos, psi, yaw_rate, p)
% Yaw at yaw_rate; with sweep_hold > 0, also hold the spot the sweep began
% turning at: fly back towards it at sweep_hold x the offset, at most v_turn.
% Off by default (zero velocity): in Isaac the drone's position estimate does
% not see the drift during a sweep, so the hold only added motion.
if ~(p.nav.sweep_hold > 0)
    cmd = command(nav.exec_dir, 0, yaw_rate);
    return
end
v = p.nav.sweep_hold * (nav.sweep_anchor - pos);
n = norm(v);
if n > p.nav.v_turn
    v = v * (p.nav.v_turn / n);
end
cmd = command(0, 0, yaw_rate);
cmd.u = rot2d(psi)' * v;
end

function D = dirs()
D = [1 0; 0 1; -1 0; 0 -1];   % forward, left, back, right
end

function d = toward(d, hand)
% Direction of the wall side: left for hand = +1, right for hand = -1.
d = mod(d + (hand < 0) * 2, 4) + 1;
end

function d = away(d, hand)
% Direction away from the wall: right for hand = +1, left for hand = -1.
d = mod(d + (hand > 0) * 2, 4) + 1;
end
