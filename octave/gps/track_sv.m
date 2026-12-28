function [results,logs] = track_sv(reader,sv,cfg)
%track_sv coarse acquisition, carrier and PRN tracking, bit sync, nav
%decoding and satellite transmission time for one satellite.
%
%   This is the tracking loop from the writeup, from course acquisition to
%   satellite transmission time for every epoch (one epoch per block of
%   cfg.prns_per_correlation PRNs).
%
%   reader  wav_iq_reader_class for the recording
%   sv      satellite PRN number
%   cfg     settings (see gps_receiver.m)
%
%   results.sv      sv number
%   results.block   epoch (block) numbers that have a resolved transmission time
%   results.ftsv    fractional uncorrected sv transmission time {t_s} (s)
%   results.tsv     uncorrected sv transmission time t_s (s of GPS week)
%   results.sample  sample number in the wav file that each epoch refers to
%   results.tows    TOWs of the subframes that were found
%   logs            things to plot

c = 2.99792458e8;%speed of light m/s
chips_per_second=1023000;%C/A code chip rate
prn_len=1023;%number of chips till the code starts repeating
prns_per_second=chips_per_second/prn_len;

Fs=reader.Fs;
number_of_samples_per_chip=Fs/chips_per_second;
prns_per_correlation=cfg.prns_per_correlation;
samples_per_prn=Fs/prns_per_second;
samples_per_correlation=samples_per_prn*prns_per_correlation;
assert(samples_per_prn==round(samples_per_prn),'sample rate needs to be a multiple of 1kHz');
assert(prns_per_correlation<=20,'for the ambiguity resolution to work we cant have more than 20 prns in a block');

results.sv=sv;
results.block=[];
results.ftsv=[];
results.tsv=[];
results.sample=[];
results.tows=[];

%prn nco
prn_nco=prn_block_nco_class();
prn_nco.block_len=samples_per_correlation;
prn_nco.Fs=Fs;
prn_nco.sv=sv;
prn_nco.phase=0;
prn_nco.frequency=1023;
%

%gains for EL prn_nco freq and phase update
chip_tracking_error_phase_gain=cfg.chip_tracking_error_phase_gain;
chip_tracking_error_freq_gain=cfg.chip_tracking_error_freq_gain;

%integration and dump
integrate_and_dump=integrate_and_dump_class();
%

%agc
agc=agc_class();
%

%phase tracker
carrier_tracker=carrier_point_bpsk_phase_tracker_class();
carrier_tracker.phase_error_gain=cfg.carrier_phase_error_gain;
%

%2d search
search_2d=search_2d_for_prn_class();
search_2d.Fs=Fs;
search_2d.max_freq_offset_to_try_in_hz=cfg.max_freq_offset_to_try_in_hz;
search_2d.prn_block=prn_nco.next();
search_2d.prn_len=samples_per_prn;
%

%bit sync and nav decoder
bit_sync=bit_sync_class();
bit_sync.verbose=cfg.verbose;
ca_nav_decoder=ca_nav_decoder_class();
ca_nav_decoder.verbose=cfg.verbose;
%

%for carrier freq that has no class for it
frequency_offset_gain=cfg.frequency_offset_gain;
freq_offset=0;
carrier_freq_phase_remainder=0;
carrier_freq_phase_count=0;

use_carrier_aiding=cfg.use_carrier_aiding;
tuner_frequency_offset_for_carrier_aiding=cfg.tuner_frequency_offset_for_carrier_aiding;

%for switching btween searching and tracking states
locked=false;
ambi_resolved=false;
sv_tx_int_tow_counter=nan;

%logs
number_of_blocks=floor(cfg.number_of_samples/samples_per_correlation)-1;
logs.time=nan(number_of_blocks,1);
logs.prn_points=nan(number_of_blocks*prns_per_correlation,1);
logs.agc=nan(number_of_blocks,1);
logs.freq_offset=nan(number_of_blocks,1);
logs.chip_tracking_error=nan(number_of_blocks,1);
logs.carrier_phase_error_signal=nan(number_of_blocks,1);
logs.prn_frequency=nan(number_of_blocks,1);
prn_point_count=0;

%run through blocks of signal
for m=1:number_of_blocks

    %approx start time in secs
    block_start_sample=cfg.start_sample+samples_per_correlation*m;
    block_approx_start_time_wrt_start_of_signal=(block_start_sample-cfg.start_sample)/Fs;

    %get a block of prn from the prn nco
    prn_nco.next();
    %get a block of signal
    a_org=reader.read(block_start_sample,samples_per_correlation);

    %if not locked
    if(~locked)
        %search for signal changing the prn phase given a nominal 1023
        %chips/s chip rate and also the carrier freq
        search_2d.search(a_org);
        %use the search result to adjust the carrier freq,
        %the prn nco phase, and also the agc gain.
        freq_offset=search_2d.frequency_offset_in_hz;
        prn_nco.phase=-(search_2d.chip_offset_in_samples-1)/number_of_samples_per_chip;
        prn_nco.frequency=1023;
        prn_nco.next();
        agc.agc_val=(1/search_2d.correlation);
        carrier_freq_phase_remainder=0;
        carrier_freq_phase_count=0;
        carrier_tracker.phase_offset=0;
        carrier_tracker.frequency_offset=0;

        %print the search result
        if(cfg.verbose)
            fprintf('--2d search estimation--\n');
            fprintf('frequency_offset_in_hz=%f\n',freq_offset);
            fprintf('prn_nco_phase=%f\n',prn_nco.phase);
            fprintf('agc_val=%f\n',agc.agc_val);
        end

        %say we are locked
        locked=true;

        %say we haven't got the prn ambi resolved
        ambi_resolved=false;
    end

    %carrier_freq_phase,carrier_freq_phase_remainder and
    %carrier_freq_phase_count are for last sample in a_org
    %after the floowoing is done.
    a_slow_spinning=a_org.*exp( ...
        -2*pi*1i*([1:samples_per_correlation].*(freq_offset/Fs)+carrier_freq_phase_remainder) ...
        )';
    carrier_freq_phase=samples_per_correlation*(freq_offset/Fs)+carrier_freq_phase_remainder;
    carrier_freq_phase_remainder=mod(carrier_freq_phase,1);
    carrier_freq_phase_count=carrier_freq_phase_count+round(carrier_freq_phase-carrier_freq_phase_remainder);

    %correlate slow spinning signal with prn block and integrate and dump
    %over each prn not crossing prn boundries
    integrate_and_dump.next(a_slow_spinning.*prn_nco.block,prn_nco.zero_phase_crossing_index);
    %agc for normalized dumped points
    agc.update(integrate_and_dump.dumps./integrate_and_dump.dumps_count);

    %carrier phase tracking
    tracking_output=carrier_tracker.update(agc.signal_out);

    %update carrier frequency (not phase!)
    %unlock if it goes out of bounds
    freq_offset=freq_offset-frequency_offset_gain*carrier_tracker.frequency_offset;
    if(abs(freq_offset)>search_2d.max_freq_offset_to_try_in_hz)
        locked=false;
        ambi_resolved=false;
        fprintf('sv %d unlocked at %.3fs due to carrier offset too big\n',sv,block_approx_start_time_wrt_start_of_signal);
    end

    %calc EL chip error
    matched_prn_early=circshift( prn_nco.block, -1 );
    matched_prn_late=circshift( prn_nco.block, +1 );
    chip_tracking_early=(sum(a_slow_spinning.*matched_prn_early)*(agc.agc_val/samples_per_correlation));
    chip_tracking_late=(sum(a_slow_spinning.*matched_prn_late)*(agc.agc_val/samples_per_correlation));
    chip_tracking_error=(abs(chip_tracking_early)-abs(chip_tracking_late));

    %use EL chip error to adjust chip phase. frequency uses either
    %carrier aiding or EL chip error
    prn_nco.phase=prn_nco.phase+chip_tracking_error*chip_tracking_error_phase_gain/2;
    %if carrier aiding
    if(use_carrier_aiding)
        prn_nco.frequency=(tuner_frequency_offset_for_carrier_aiding-freq_offset)/(1540*1000)+1023;
    else
        prn_nco.frequency=prn_nco.frequency+chip_tracking_error*chip_tracking_error_freq_gain;
    end

    %bit sync to find start of bits and create a mod 20 counter for the
    %prns coming in
    bit_sync.bit_sync_update(tracking_output);
    %look through each prn for a subframe
    processed_block_contains_start_of_subframe=false;
    for yy=1:numel(bit_sync.prn_numbers)

        %if prn point has index 0 then we are at the start of a bit
        if(bit_sync.prn_numbers(yy)==0)
            bit_point=bit_sync.bit_points(yy);
            %decode nav bit point
            ca_nav_decoder.update(bit_point);
            %if we have a subframe
            if(ca_nav_decoder.subframe_bad_word_count<10)
                %then we have the time of the start of this prn
                sv_tx_int_tow_counter=ca_nav_decoder.tow;
                processed_block_contains_start_of_subframe=true;
                results.tows(end+1)=ca_nav_decoder.tow;
                fprintf('sv %d subframe ID=%d TOW %s gps found at %.3fs\n',sv,ca_nav_decoder.subframe_id,gps_tow_to_str(ca_nav_decoder.tow),block_approx_start_time_wrt_start_of_signal);
            end

        end

        %unlock if prn corr goes too low
        if(abs(tracking_output(yy))<0.125)
            if(locked)
                fprintf('sv %d unlocked at %.3fs\n',sv,block_approx_start_time_wrt_start_of_signal);
            end
            locked=false;
            ambi_resolved=false;
        end

    end

    %for 1 sec ambi and sync on subframe
    if(processed_block_contains_start_of_subframe)
        %phase such that the zero crossing is in the first prn.
        %each tracking output is the dump of a prn that has already finished
        %so bit_sync.prn_numbers(end) is the number of the last finished prn
        %and the nco is now in the one after it, hence the +1. (the writeup
        %didn't have the +1 which made tsv 1ms early for all svs)
        prn_nco.phase=mod(prn_nco.phase,prn_nco.prn_len)+1023*(bit_sync.prn_numbers(end)+1);%for this to work we cant have more than 20 prns in a block
        %ambi resolved here for sure
        ambi_resolved=true;
    else
        if(prn_nco.phase>=(50*20*prn_nco.prn_len))
            sv_tx_int_tow_counter=sv_tx_int_tow_counter+1;%update sec as subframes only happen every 6 secs
        end
        prn_nco.phase=mod(prn_nco.phase,50*20*prn_nco.prn_len);%1sec
    end

    if(ambi_resolved)
        %uncorrected sv time in seconds
        uncorrected_sv_time_in_seconds=sv_tx_int_tow_counter+((prn_nco.phase/1023)/prns_per_second);

        %uncorrected fractional sv time in seconds
        uncorrected_fractional_sv_time_in_seconds=mod(((prn_nco.phase)/1023)/prns_per_second,1);

        results.block(end+1)=m;
        results.ftsv(end+1)=uncorrected_fractional_sv_time_in_seconds;
        results.tsv(end+1)=uncorrected_sv_time_in_seconds;
        %the nco phase is for the first sample after this block
        results.sample(end+1)=block_start_sample+samples_per_correlation;

        if(cfg.verbose&&(mod(numel(results.block),round(prns_per_second/prns_per_correlation))==1))
            fprintf('sv %d block=%d tsv=%.9f\n',sv,m,uncorrected_sv_time_in_seconds);
        end

    end

    %logs
    logs.time(m)=(block_start_sample+samples_per_correlation-cfg.start_sample)/Fs;
    logs.agc(m)=agc.agc_val;
    logs.freq_offset(m)=freq_offset;
    logs.chip_tracking_error(m)=chip_tracking_error;
    logs.carrier_phase_error_signal(m)=carrier_tracker.carrier_phase_error_signal;
    logs.prn_frequency(m)=prn_nco.frequency;
    n=numel(tracking_output);
    logs.prn_points(prn_point_count+(1:n))=tracking_output;
    prn_point_count=prn_point_count+n;

end
logs.prn_points=logs.prn_points(1:prn_point_count);

end
