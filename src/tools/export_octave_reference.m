%export_octave_reference writes src/tests/data/*.txt from the Octave code so
%the C++ tests can check they give the same answers.
%
% G12 on demo.wav  from octave/gps/track_sv.m
% (E11 is in export_octave_reference_gal.m as Octave can only load one
%  prn_block_nco_class per session)
% butter coefficients, cacode first chips, the MAD constant
%
%Run from the src/tools folder:
%  octave export_octave_reference.m
%  octave export_octave_reference_gal.m

1;

function write_vector(fid,name,v)
    fprintf(fid,'%s',name);
    fprintf(fid,' %.17g',v);
    fprintf(fid,'\n');
end

function write_complex(fid,name,v)
    fprintf(fid,'%s',name);
    v=v(:).';
    fprintf(fid,' %.17g',[real(v);imag(v)]);
    fprintf(fid,'\n');
end

here=fileparts(mfilename('fullpath'));
repo=fullfile(here,'..','..');
data_dir=fullfile(here,'..','tests','data');
if(~exist(data_dir,'dir'))mkdir(data_dir);end
demo=fullfile(repo,'octave','gal','demo.wav');
pkg load signal

%----constants
fid=fopen(fullfile(data_dir,'octave_constants.txt'),'w');
[b,a]=butter(2,10/(1000/2));
write_vector(fid,'butter_2_10_1000_b',b);
write_vector(fid,'butter_2_10_1000_a',a);
[b,a]=butter(2,125/(1000/2));
write_vector(fid,'butter_2_125_1000_b',b);
write_vector(fid,'butter_2_125_1000_a',a);
write_vector(fid,'mad_constant',-1/(sqrt(2)*erfcinv(3/2)));
addpath(fullfile(repo,'octave','gps'));
octal=zeros(1,32);
for sv=1:32
    c=cacode(sv);
    octal(sv)=bin2dec(sprintf('%d',c(1:10)));
end
write_vector(fid,'cacode_first10_decimal',octal);
x=linspace(0,15345.123456789,120001)+(-3.25);
write_vector(fid,'linspace_check_idx',[0 1 59999 60000 60001 120000]);
write_vector(fid,'linspace_check_val',x([0 1 59999 60000 60001 120000]+1));
fclose(fid);

%----G12 from octave/gps track_sv
cfg=struct();
cfg.filename=demo;
cfg.amount_of_wav_file_to_use_in_seconds=inf;
cfg.wav_file_offset_in_seconds=0;
cfg.tuner_frequency_offset_for_carrier_aiding=-11000;
cfg.use_carrier_aiding=true;
cfg.prns_per_correlation=15;
cfg.max_freq_offset_to_try_in_hz=20000;
cfg.chip_tracking_error_phase_gain=0.25/2;
cfg.chip_tracking_error_freq_gain=(1/2000)*2;
cfg.carrier_phase_error_gain=0.18/2;
cfg.frequency_offset_gain=0.25*2;
cfg.verbose=false;
reader=wav_iq_reader_class(demo);
cfg.start_sample=1;
cfg.number_of_samples=reader.total_samples;
sv=12;
%the first search exactly as track_sv does it
spc=8000*15;
prn_nco=prn_block_nco_class();
prn_nco.block_len=spc;prn_nco.Fs=8e6;prn_nco.sv=sv;prn_nco.phase=0;prn_nco.frequency=1023;
search_2d=search_2d_for_prn_class();
search_2d.Fs=8e6;search_2d.max_freq_offset_to_try_in_hz=20000;
search_2d.prn_block=prn_nco.next();search_2d.prn_len=8000;
search_2d.search(reader.read(1+spc,spc));
[results,logs]=track_sv(reader,sv,cfg);
fid=fopen(fullfile(data_dir,'octave_demo_G12.txt'),'w');
write_vector(fid,'search',[search_2d.frequency_offset_in_hz,search_2d.chip_offset_in_samples,search_2d.correlation]);
write_vector(fid,'freq_offset',logs.freq_offset);
write_vector(fid,'agc',logs.agc);
write_vector(fid,'chip_tracking_error',logs.chip_tracking_error);
write_vector(fid,'carrier_phase_error_signal',logs.carrier_phase_error_signal);
write_vector(fid,'prn_frequency',logs.prn_frequency);
write_complex(fid,'prn_points',logs.prn_points);
fclose(fid);
rmpath(fullfile(repo,'octave','gps'));

fprintf('wrote reference data to %s\n',data_dir);
