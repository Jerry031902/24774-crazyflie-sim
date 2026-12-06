function [sim_log, m, csv_file] = run_json_mission(mission, varargin)
%RUN_JSON_MISSION  Fly a real-drone mission file in the 2-D simulator and save the run as CSV.
%   run_json_mission('one_box')                       % real/missions/one_box.json
%   run_json_mission('../real/missions/one_box.json') % or a path
%   run_json_mission('one_box', 'nav', struct('vCruise', 0.3, 'vFollow', 0.2))
%   [sim_log, m, csv_file] = run_json_mission('two_boxes', 'plot', false, 'seed', 2);
%
%   All five missions, no figures:
%   for f = {'straight', 'one_box', 'two_boxes', 'thin_wall', 'wide_wall'}
%       run_json_mission(f{1}, 'plot', false);
%   end
%
%   Reads the same file that real/wedgebug_mission.py flies on the drone
%   and sim/run_sim.py --mission flies in Isaac Sim: start, psi0_deg,
%   waypoints, goal, fence, max_time, obstacles, and "nav" settings named
%   as the drone's wbnav parameters (vCruise -> p.nav.v_cruise). The 'nav'
%   option adds to and overrides them, as --nav does on the drone. The
%   room is the file's "room" [xmin xmax ymin ymax] if it has one, else
%   the fence plus 1 m on every side: the same walls as Isaac Sim
%   (sim/navigation/missions.py). Obstacle heights do not matter in 2-D.
%
%   Options:
%     'nav'      struct of navigator settings by drone name
%     'seed'     random seed (default p.seed)
%     'plot'     plot_results figure (default true)
%     'animate'  animate_run playback (default false)
%     'csv'      output file (default build/missions/<name>_matlab.csv
%                in the repository)
%
%   The CSV has one row per tick from the start of navigation:
%     t_s, x_m, y_m, vx_m_s, vy_m_s, yaw_rad,
%     nav_mode (1 GO_TO_GOAL, 2 AVOID, 3 DONE),
%     nav_phase (0 none, 1 sweep, 2 pass, 3 align, 4 follow, 5 overshoot),
%     nav_wp (0-based, as on the drone),
%     range_front_m, range_left_m, range_back_m, range_right_m (Inf = no return),
%     cmd_forward_m_s, cmd_left_m_s, cmd_yaw_rate_rad_s
%   the columns sim/navigation/sim2d.py --csv writes, and that
%   real/compare_runs.py reads next to the drone and Isaac Sim runs.
%   There is no baseline (untimestamped) navigator here: compare that in
%   Isaac Sim (run_sim.py --baseline) or sim2d.py --baseline.

ROOM_MARGIN = 1.0;   % [m], as ROOM_MARGIN_M in sim/navigation/missions.py

here = fileparts(mfilename('fullpath'));
repo = fileparts(here);
setup_paths();

parser = inputParser;
parser.addParameter('nav', struct(), @isstruct);
parser.addParameter('seed', [], @(v) isempty(v) || (isnumeric(v) && isscalar(v)));
parser.addParameter('plot', true, @(v) islogical(v) || isnumeric(v));
parser.addParameter('animate', false, @(v) islogical(v) || isnumeric(v));
parser.addParameter('csv', '', @(v) ischar(v) || isstring(v));
parser.parse(varargin{:});
opt = parser.Results;

%% Mission file: a name in real/missions, or a path (as given, or from the repository root)
mission = char(mission);
if ~contains(mission, {'/', '\'}) && ~endsWith(mission, '.json')
    file = fullfile(repo, 'real', 'missions', [mission '.json']);
elseif isfile(mission)
    file = mission;
else
    file = fullfile(repo, mission);
end
if ~isfile(file)
    error('run_json_mission:file', 'No mission file %s', mission);
end
J = jsondecode(fileread(file));
[~, stem] = fileparts(file);
name  = field_or(J, 'name', stem);
start = as_row(field_or(J, 'start', [0 0]));
goal  = as_row(J.goal);

waypoints = field_or(J, 'waypoints', []);
if iscell(waypoints)
    waypoints = cell2mat(cellfun(@as_row, waypoints, 'UniformOutput', false));
elseif ~isempty(waypoints) && size(waypoints, 2) ~= 2 && numel(waypoints) == 2
    waypoints = as_row(waypoints);
end

if isfield(J, 'fence')
    fence = as_row(J.fence);
elseif isfield(J, 'xlim') && isfield(J, 'ylim')   % as wedgebug_mission.py: 0.1 m inside the room
    fence = [J.xlim(1) + 0.1, J.xlim(2) - 0.1, J.ylim(1) + 0.1, J.ylim(2) - 0.1];
else
    error('run_json_mission:fence', '%s: no fence [xmin xmax ymin ymax] (or xlim/ylim)', file);
end
if isfield(J, 'room')
    room = as_row(J.room);
elseif isfield(J, 'xlim') && isfield(J, 'ylim')
    room = [as_row(J.xlim) as_row(J.ylim)];
else
    room = fence + ROOM_MARGIN * [-1 1 -1 1];
end

% jsondecode gives a struct array when every obstacle has the same fields,
% a cell array when they differ, and [] for none.
obstacles = {};
O = field_or(J, 'obstacles', []);
if isstruct(O), O = num2cell(O); end
for i = 1:numel(O)
    o = O{i};
    switch o.kind
        case 'box'
            obstacles{end+1} = obstacle_rect(as_row(o.center), as_row(o.size), field_or(o, 'angle_deg', 0)); %#ok<AGROW>
        case 'cylinder'
            obstacles{end+1} = obstacle_circle(as_row(o.center), o.radius); %#ok<AGROW>
        otherwise
            error('run_json_mission:obstacle', 'Unknown obstacle kind %s', o.kind);
    end
end

%% Parameters: as the drone runner sets the drone
p = default_params();
p.map.xlim = room(1:2);
p.map.ylim = room(3:4);
p.psi0  = deg2rad(field_or(J, 'psi0_deg', 0));
p.t_max = field_or(J, 'max_time', 120);
if ~isempty(opt.seed), p.seed = opt.seed; end
settings = field_or(J, 'nav', struct());
extra = fieldnames(opt.nav);
for i = 1:numel(extra)
    settings.(extra{i}) = opt.nav.(extra{i});
end
p = apply_nav_settings(p, settings);

%% Fly it
env     = make_environment(p, obstacles);
sim_log = run_simulation(start, waypoints, goal, env, p);
m       = compute_metrics(sim_log, env, p);
fprintf('Mission %s (%s)\n', name, file);
print_metrics(m);

%% CSV, one row per tick
if strlength(string(opt.csv)) == 0
    csv_file = fullfile(repo, 'build', 'missions', [name '_matlab.csv']);
else
    csv_file = char(opt.csv);
end
folder = fileparts(csv_file);
if ~isempty(folder) && ~isfolder(folder), mkdir(folder); end
columns = {'t_s', 'x_m', 'y_m', 'vx_m_s', 'vy_m_s', 'yaw_rad', 'nav_mode', 'nav_phase', 'nav_wp', ...
           'range_front_m', 'range_left_m', 'range_back_m', 'range_right_m', ...
           'cmd_forward_m_s', 'cmd_left_m_s', 'cmd_yaw_rate_rad_s'};
M = [sim_log.t(:), sim_log.x, sim_log.psi(:), sim_log.mode(:), sim_log.phase(:), sim_log.wp(:) - 1, ...
     sim_log.ranges, sim_log.u_body, sim_log.yaw_rate(:)];
fid = fopen(csv_file, 'w');
if fid < 0
    error('run_json_mission:csv', 'Cannot write %s', csv_file);
end
closer = onCleanup(@() fclose(fid));
fprintf(fid, '%s\n', strjoin(columns, ','));
fprintf(fid, [strjoin(repmat({'%.9g'}, 1, numel(columns)), ','), '\n'], M');   % Inf/NaN print as Inf/NaN
clear closer
fprintf('CSV: %s\n', csv_file);

%% Figures
if opt.plot
    plot_results(sim_log, env, p, m);
end
if opt.animate
    animate_run(sim_log, env, p);
end
end


function p = apply_nav_settings(p, settings)
% Drone wbnav name -> p field: the names in sim/navigation/firmware_nav.py.
map = {'vCruise', 'v_cruise'; 'vFollow', 'v_follow'; 'kStop', 'k_stop'; 'kYaw', 'k_yaw';
       'yawTol', 'yaw_tol'; 'yawFreeRadius', 'yaw_free_radius'; 'dSweep', 'd_sweep';
       'sweepSettle', 'sweep_settle'; 'sweepTurnRate', 'sweep_turn_rate'; 'sweepHold', 'sweep_hold';
       'sweepHalf', 'sweep_half'; 'sweepRate', 'sweep_rate'; 'edgeJump', 'edge_jump';
       'passMargin', 'pass_margin'; 'tangentClearance', 'tangent_clearance'; 'passMax', 'pass_max';
       'maxSweeps', 'max_sweeps'; 'maxWinding', 'max_winding'; 'dSide', 'd_side';
       'dDetect', 'd_detect'; 'dWall', 'd_wall'; 'dOpen', 'd_open'; 'dClose', 'd_close';
       'cornerMargin', 'corner_margin'; 'vTurn', 'v_turn'; 'wpTol', 'wp_tol';
       'leaveMargin', 'leave_margin'; 'loopTol', 'loop_tol'; 'loopMinTravel', 'loop_min_travel';
       'hysteresis', 'hysteresis'; 'wallFitTravel', 'wall_fit_travel'; 'wallFitMax', 'wall_fit_max';
       'wallFitGain', 'wall_fit_gain'};
names = fieldnames(settings);
for i = 1:numel(names)
    key = names{i};
    value = double(settings.(key));
    row = find(strcmp(map(:, 1), key), 1);
    if ~isempty(row)
        p.nav.(map{row, 2}) = value;
    elseif strcmp(key, 'yawRateMax')
        p.yaw_rate_max = value;
    elseif strcmp(key, 'rangerFov')
        p.ranger.fov = value;
    elseif strcmp(key, 'rangerRangeMax')
        p.ranger.range_max = value;
    else
        error('run_json_mission:nav', 'Unknown navigator setting %s; use the drone''s wbnav names, e.g. vCruise', key);
    end
end
end


function v = field_or(s, name, default)
if isfield(s, name) && ~isempty(s.(name))
    v = s.(name);
else
    v = default;
end
end


function r = as_row(v)
r = double(v(:)');
end
