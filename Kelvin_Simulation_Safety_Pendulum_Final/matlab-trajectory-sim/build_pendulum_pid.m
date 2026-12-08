function info = build_pendulum_pid(force,profile)
%BUILD_PENDULUM_PID Build the original C PID/mixer in an isolated MEX profile.
% No firmware source, PID gain, or repository build configuration is edited.
if nargin<1, force=false; end
if nargin<2, profile='legacy'; end
assert(ismember(profile,{'legacy','47-17'}),'Unknown isolated PID profile');
root=fileparts(mfilename('fullpath')); repo=fileparts(root);
folder='matlab_pendulum';mex_name='pendulum_pid_mex';
if strcmp(profile,'47-17'),folder='matlab_pendulum_4717';mex_name='pendulum_pid_4717_mex';end
out=fullfile(repo,'build',folder); if ~isfolder(out), mkdir(out); end
config=fileread(fullfile(repo,'build','include','generated','autoconf.h'));
if strcmp(profile,'legacy')
config=regexprep(config,'(?m)^#define CONFIG_CRAZYFLIE_21_PLUS[^\n]*','/* 2.1+ disabled in this isolated MATLAB profile */');
config=regexprep(config,'(?m)^#define CONFIG_CRAZYFLIE_THRUST_UPGRADE_KIT[^\n]*','');
if ~contains(config,'#define CONFIG_CRAZYFLIE_LEGACY_PROPELLERS ')
    config=[config newline '#define CONFIG_CRAZYFLIE_LEGACY_PROPELLERS 1' newline];
end
else
    assert(contains(config,'#define CONFIG_CRAZYFLIE_21_PLUS 1') && contains(config,'#define CONFIG_ENABLE_THRUST_BAT_COMPENSATED 1'), ...
        'Aligned profile requires the existing Isaac 47-17 firmware configuration');
end
private_config=fullfile(out,'autoconf.h');
changed=~isfile(private_config) || ~strcmp(fileread(private_config),config);
if changed, fid=fopen(private_config,'w'); assert(fid>=0); c=onCleanup(@()fclose(fid)); fprintf(fid,'%s',config); clear c; end
sources={'src/modules/src/controller/controller_pid.c', ...
    'src/modules/src/controller/position_controller_pid.c', ...
    'src/modules/src/controller/attitude_pid_controller.c', ...
    'src/modules/src/power_distribution_quadrotor.c', ...
    'src/utils/src/pid.c','src/utils/src/filter.c','src/utils/src/num.c'};
sources=cellfun(@(s)fullfile(repo,s),sources,'UniformOutput',false);
sources=[{fullfile(root,'src','pendulum','native','pendulum_pid_mex.c')},sources];
binary=fullfile(out,[mex_name '.' mexext]);
dependencies=[sources,{fullfile(repo,'src','platform','interface','platform_defaults.h'), ...
    fullfile(repo,'src','platform','interface','platform_defaults_cf2.h'),[mfilename('fullpath') '.m']}];
rebuild=force || changed || ~isfile(binary);
if ~rebuild
    b=dir(binary);
    for i=1:numel(dependencies), d=dir(dependencies{i}); if isempty(d) || d.datenum>b.datenum, rebuild=true; end; end
end
if rebuild
    clear pendulum_pid_mex;
    clear pendulum_pid_4717_mex;
    inc={'src/modules/interface','src/modules/interface/controller','src/hal/interface', ...
        'src/utils/interface','src/utils/interface/lighthouse','src/config', ...
        'src/drivers/interface','src/platform/interface','vendor/CMSIS/CMSIS/DSP/Include', ...
        'vendor/CMSIS/CMSIS/Core/Include'};
    flags=cellfun(@(s)['-I' fullfile(repo,s)],inc,'UniformOutput',false);
    mex('-R2018a','-DUNIT_TEST_MODE',['-I' out],flags{:}, ...
        'CFLAGS=$CFLAGS -O3 -fno-strict-aliasing -Wno-address-of-packed-member', ...
        ['-I' fullfile(repo,'src','modules','src','controller')], ...
        sources{[1:2 4:end]},'-outdir',out,'-output',mex_name);
end
addpath(out); info=feval(mex_name,'info');info.mex_name=mex_name;
info.source_files=sources;info.private_config=private_config;
info.original_sources_unmodified=true;
end
