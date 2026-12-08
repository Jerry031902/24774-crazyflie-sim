function export_payload_length_fixtures(output_dir)
% Export actual MATLAB guard/recovery results for independent Python parity.
setup_paths();info=build_native_pendulum();table=jsondecode(fileread(fullfile(output_dir,'CALIBRATION.json')));
records=struct([]);
for ell=[.1 .2 .25]
 h=native_pendulum_params(info.manifest);h.length=ell;s=payload_length_safety('init',h,table);
 r=struct('length_m',ell,'radius_m',s.radius_m,'velocities_m_s',[0 .01 .1 .2 .5 .9 1], ...
  'distances_m',arrayfun(@(v)payload_length_safety('distance',s,v),[0 .01 .1 .2 .5 .9 1]), ...
  'recovery',payload_length_safety('recovery',s,info.manifest.recovery));
 if isempty(records),records=r;else,records(end+1)=r;end %#ok<AGROW>
end
fid=fopen(fullfile(output_dir,'PYTHON_PARITY_FIXTURES.json'),'w');fprintf(fid,'%s\n',jsonencode(records,'PrettyPrint',true));fclose(fid);
end
