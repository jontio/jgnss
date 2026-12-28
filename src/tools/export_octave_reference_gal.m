%export_octave_reference_gal writes src/tests/data/octave_demo_E11.txt
%
% E11 on demo.wav  from the gal_test.m tracking loop and post processing using
%                  the octave/gal classes (copied here rather than running
%                  gal_test.m as that tries to install packages)
%
%Run from the src/tools folder:  octave export_octave_reference_gal.m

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

%----E11 from the gal_test.m loop with the octave/gal classes
addpath(fullfile(repo,'octave','gal'));
filename=demo;
tuner_frequency_offset_for_carrier_aiding=-11000;
use_carrier_aiding=true;
gnss_system='GAL';
gal_use_pilot=true;
sv=11;
c = 2.99792458e8;
chips_per_second=1023000*2;
prn_length=1023*4*2;
prns_per_second=chips_per_second/prn_length;
[y,Fs]=audioread(filename);
y=y(:,1)+1i*y(:,2);
number_of_samples_per_chip=Fs/chips_per_second;
prns_per_correlation=2;
samples_per_prn=Fs/prns_per_second;
samples_per_correlation=samples_per_prn*prns_per_correlation;
prn_nco=prn_block_nco_class();
prn_nco.gnss=gnss_system;
prn_nco.block_len=samples_per_correlation;
prn_nco.Fs=Fs;
prn_nco.sv=sv;
prn_nco.use_pilot_prn=gal_use_pilot;
chip_tracking_error_phase_gain=0.25/2;
chip_tracking_error_freq_gain=(1/2000)*2;
integrate_and_dump=integrate_and_dump_class();
agc=agc_class();
carrier_tracker=carrier_point_bpsk_phase_tracker_class();
carrier_tracker.phase_error_gain=0.18/2;
search_2d=search_2d_for_prn_class();
search_2d.Fs=Fs;
search_2d.max_freq_offset_to_try_in_hz=20000;
search_2d.prn_block=prn_nco.next();
search_2d.prn_len=samples_per_prn;
carrier_tracker_fast_points=carrier_point_bpsk_phase_tracker_class();
carrier_tracker_fast_points.phase_error_gain=0.18/4;
sub_sample_factor=4;
carrier_tracker_fast_points.prn_frequency=250*sub_sample_factor;
carrier_tracker_fast_points.lpf_3db_freq=125;
prn_point_log=[];agc_log=[];freq_offset_log=[];chip_tracking_error_log=[];carrier_phase_error_signal_log=[];prn_freq_offset_log=[];
frequency_offset_gain=0.35;
freq_offset=0;carrier_freq_phase_remainder=0;carrier_freq_phase_count=0;
carrier_aiding_factor=2;
locked=false;
first_search=[];
for m=1:floor((numel(y)-1)/samples_per_correlation-1)
    block_start_sample=samples_per_correlation*m+1;
    prn_nco.next();
    a_org=y(samples_per_correlation*m+1:samples_per_correlation*(m+1));
    if(~locked)
        search_2d.search(a_org);
        if(isempty(first_search))first_search=[search_2d.frequency_offset_in_hz,search_2d.chip_offset_in_samples,search_2d.correlation];end
        freq_offset=search_2d.frequency_offset_in_hz;
        prn_nco.phase=-(search_2d.chip_offset_in_samples-1)/number_of_samples_per_chip;
        prn_nco.next();
        agc.agc_val=(1/search_2d.correlation);
        carrier_freq_phase_remainder=0;
        carrier_tracker.phase_offset=0;
        carrier_tracker.frequency_offset=0;
        carrier_tracker_fast_points.phase_offset=0;
        carrier_tracker_fast_points.frequency_offset=0;
        carrier_freq_phase_count=0;
        locked=true;
    end
    a_slow_spinning=a_org.*exp( ...
        -2*pi*1i*([1:samples_per_correlation].*(freq_offset/Fs)+carrier_freq_phase_remainder) ...
        )';
    carrier_freq_phase=samples_per_correlation*(freq_offset/Fs)+carrier_freq_phase_remainder;
    carrier_freq_phase_remainder=mod(carrier_freq_phase,1);
    carrier_freq_phase_count=carrier_freq_phase_count+round(carrier_freq_phase-carrier_freq_phase_remainder);
    integrate_and_dump.next(a_slow_spinning.*prn_nco.block,prn_nco.zero_phase_crossing_index);
    agc.update(integrate_and_dump.dumps./integrate_and_dump.dumps_count);
    agc.signal_out=carrier_tracker.update(agc.signal_out);
    if(sub_sample_factor>1)
        fast_points=agc.agc_val*sum(reshape(a_slow_spinning.*prn_nco.block,[samples_per_correlation/(sub_sample_factor*prns_per_correlation),(sub_sample_factor*prns_per_correlation)]))/(samples_per_correlation/(sub_sample_factor*prns_per_correlation));
        fast_points=carrier_tracker_fast_points.update(fast_points);
        carrier_tracker.frequency_offset=carrier_tracker_fast_points.frequency_offset;
    end
    freq_offset=freq_offset-frequency_offset_gain*carrier_tracker.frequency_offset;
    if(abs(freq_offset)>search_2d.max_freq_offset_to_try_in_hz)
        locked=false;
    end
    for yy=1:numel(agc.signal_out)
        if(abs(agc.signal_out(yy))<0.125)
            locked=false;
        end
    end
    matched_prn_early=circshift( prn_nco.block, -1 );
    matched_prn_late=circshift( prn_nco.block, +1 );
    chip_tracking_early=(sum(a_slow_spinning.*matched_prn_early)*(agc.agc_val/samples_per_correlation));
    chip_tracking_late=(sum(a_slow_spinning.*matched_prn_late)*(agc.agc_val/samples_per_correlation));
    chip_tracking_error=(abs(chip_tracking_early)-abs(chip_tracking_late));
    prn_nco.phase=prn_nco.phase+chip_tracking_error*chip_tracking_error_phase_gain/2;
    if(use_carrier_aiding)
        prn_nco.frequency=((tuner_frequency_offset_for_carrier_aiding-freq_offset)/(1540*1000)+1023)*carrier_aiding_factor;
    else
        prn_nco.frequency=prn_nco.frequency+chip_tracking_error*chip_tracking_error_freq_gain;
    end
    carrier_phase_error_signal_log(end+1)=carrier_tracker.carrier_phase_error_signal;
    agc_log(end+1)=agc.agc_val;
    chip_tracking_error_log(end+1)=chip_tracking_error;
    freq_offset_log(end+1)=freq_offset;
    prn_freq_offset_log(end+1)=prn_nco.frequency;
    prn_point_log=cat(1,prn_point_log,agc.signal_out');
end
%secondary prn alignment as gal_test.m (heaviside(x,1) is x>=0)
rx_data=double(real(prn_point_log(1:end))>=0);
number_of_start_bits_to_search=75;
number_of_tests=5;
secondary_prn=[0 0 1 1 1 0 0 0 0 0 0 0 1 0 1 0 1 1 0 1 1 0 0 1 0 ]';%CS25
secondary_prn=repmat(secondary_prn,[1,number_of_tests]);
val_min=inf;val_max=-inf;min_loc=-1;max_loc=-1;
for k=1:number_of_start_bits_to_search
    tmp=reshape(rx_data(k:((k-1)+25*number_of_tests)),[25,number_of_tests]);
    val=sum(sum(bitxor(secondary_prn,tmp))/(25*number_of_tests));
    if(val<val_min)val_min=val;min_loc=k;end
    if(val>val_max)val_max=val;max_loc=k;end
end
inverted=0;
if((1-val_max)<val_min)
    inverted=1;
    rx_data=1-rx_data;
    loc=max_loc;
else
    loc=min_loc;
end
loc=mod(loc-1,25)+1;
rx_data=rx_data(loc:end);
fid=fopen(fullfile(data_dir,'octave_demo_E11.txt'),'w');
write_vector(fid,'search',first_search);
write_vector(fid,'freq_offset',freq_offset_log);
write_vector(fid,'agc',agc_log);
write_vector(fid,'chip_tracking_error',chip_tracking_error_log);
write_vector(fid,'carrier_phase_error_signal',carrier_phase_error_signal_log);
write_vector(fid,'prn_frequency',prn_freq_offset_log);
%cat(...,agc.signal_out') conjugates, undo that so these are the tracker outputs
write_complex(fid,'prn_points',conj(prn_point_log));
write_vector(fid,'inverted_loc',[inverted,loc]);
write_vector(fid,'aligned_bits',rx_data);
fclose(fid);
fprintf('wrote reference data to %s\n',data_dir);
