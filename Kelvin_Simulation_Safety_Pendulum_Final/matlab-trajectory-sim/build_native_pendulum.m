function info=build_native_pendulum(force)
%BUILD_NATIVE_PENDULUM Same native navigation/v5 and 47-17 PID as Isaac.
% Exports source-generated adapter/config from the canonical Python module.
if nargin<1,force=false;end
root=fileparts(mfilename('fullpath'));repo=fileparts(root);setup_paths();
out=fullfile(repo,'build','matlab_native_pendulum');if ~isfolder(out),mkdir(out);end
python=fullfile(repo,'.venv','bin','python');script=fullfile(repo,'sim','hardware_alignment','export_pendulum_alignment.py');
[status,result]=system(sprintf('"%s" "%s" --output "%s"',python,script,out));
assert(status==0,'Native source export failed: %s',result);
firmware=fullfile(repo,'real','jerry_native_pair','firmware','src');
source=fullfile(root,'src','pendulum','native_alignment','native_v5_mex.c');
binary=fullfile(out,['native_v5_mex.' mexext]);
manifest=jsondecode(fileread(fullfile(out,'alignment_manifest.json')));
fingerprint=manifest.native.fingerprint;
marker=fullfile(out,'mex_fingerprint.txt');
rebuild=force || ~isfile(binary) || ~isfile(marker) || ~strcmp(strtrim(fileread(marker)),fingerprint);
if ~rebuild,a=dir(source);b=dir(binary);rebuild=a.datenum>b.datenum;end
if rebuild
    clear native_v5_mex;
    mex('-R2018a',['-I' out],['-I' firmware], ...
        'CFLAGS=$CFLAGS -std=c11 -O2',source,fullfile(firmware,'wedgebug.c'), ...
        fullfile(firmware,'front_safety.c'),'-outdir',out,'-output','native_v5_mex');
    fid=fopen(marker,'w');fprintf(fid,'%s\n',fingerprint);fclose(fid);
end
addpath(out);pid=build_pendulum_pid(force,'47-17');
assert(abs(pid.thrust_to_torque_m-.0069928948992470565)<1e-8,'47-17 yaw torque mismatch');
assert(pid.main_hz==1000 && pid.position_hz==100 && pid.attitude_hz==500);
info=struct('manifest',manifest,'pid',pid,'export_directory',out, ...
 'scope','Native C + recovery/config alignment; MATLAB coupled plant, not PhysX or stock EKF.');
local=fullfile(root,'src','pendulum','native_alignment');
paths=[pid.source_files,{source,fullfile(out,'native_v5_adapter.c'), ...
 fullfile(root,'src','pendulum','pendulum_rhs.m'),fullfile(root,'src','pendulum','pendulum_step.m'), ...
 fullfile(root,'src','pendulum','pendulum_kinematics.m'),fullfile(root,'src','pendulum','pendulum_clearance.m'), ...
 fullfile(root,'src','env','environment_at.m'), ...
 fullfile(local,'run_native_pendulum_simulation.m'),fullfile(local,'native_recovery.m'), ...
 fullfile(local,'native_pendulum_ranger.m'),fullfile(local,'native_pendulum_clearance.m'), ...
 fullfile(local,'native_pendulum_params.m'),fullfile(local,'payload_length_safety.m'),pid.private_config, ...
 fullfile(repo,'sim','hardware_alignment','recovery.py'),fullfile(repo,'sim','ranger.py'), ...
 fullfile(repo,'sim','actuators.py'),[mfilename('fullpath') '.m']}];
hashes=struct('path',{},'sha256',{});
for i=1:numel(paths),hashes(end+1)=struct('path',paths{i},'sha256',sha256file(paths{i}));end %#ok<AGROW>
info.source_sha256=hashes;info.native_mex_sha256=sha256file(binary);
info.pid_mex_sha256=sha256file(which(pid.mex_name));
end
function s=sha256file(path)
% MATLAB installations without a JVM still need reproducible provenance.
quote=char(39);escaped=[quote strrep(path,quote,char([39 34 39 34 39])) quote];
[status,result]=system(['sha256sum -- ' escaped]);
assert(status==0 && numel(result)>=64,'Cannot hash source: %s',path);
s=lower(result(1:64));assert(all(ismember(s,'0123456789abcdef')));
end
