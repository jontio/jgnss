%Legacy GPS (L1 C/A) receiver
%
%From the "Legacy GPS receiver in Matlab" writeup (Jonti 2020). Takes an IQ
%wav recording of the L1 band, finds the satellites, tracks them, decodes the
%navigation data to get the time, and with a RINEX nav file (broadcast
%ephemerides) calculates position solutions.
%
%Change the settings below and run this script. See README.md.

clear all;
close all;
clc;
format long g;

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% settings                                                    %
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

%wav filename to use (16 bit stereo IQ as recorded by SDRuno)
%only tested with 8Ms/s samplerate
cfg.filename='../gal/demo.wav';

%amount and where to start reading the wav file. inf means to the end.
%you need at least 7 to 12 seconds to get a subframe (and the time) from
%each sv. demo.wav is only 1 second so it can only show tracking.
cfg.amount_of_wav_file_to_use_in_seconds=inf;
cfg.wav_file_offset_in_seconds=0;

%this is set in srduno. currently only needed for carrier aiding
cfg.tuner_frequency_offset_for_carrier_aiding=-11000;

%carrier aiding is less noisy for the prn tracking
cfg.use_carrier_aiding=true;

%search for visible satelites (slow, a couple of minutes)
cfg.search_for_detectable=false;

%stop if doing just a search
cfg.stop_once_search_for_detectable_finished=false;

%svs to use if search_for_detectable is false
cfg.svs=[12 6 17 19 3 14 28 24 2];%gps for demo.wav

%RINEX 2.11 or 3 GPS nav file (broadcast ephemerides) for the day of the
%recording, e.g. brdc2990.20n for 25 Oct 2020 (day 299). leave empty to skip
%position solutions. the files can be downloaded from places like
%https://cddis.nasa.gov/archive/gnss/data/daily/2020/brdc/ (free account) or
%https://igs.bkg.bund.de/root_ftp/IGS/BRDC/
cfg.rinex_nav_filename='';

%GPS week of the recording. empty means use the date in the SDRuno wav
%filename if there is one or else the nav file
cfg.gps_week=[];

%known location [latitude longitude height] e.g. from Google Earth to
%compare the solutions to. empty uses the median solution
cfg.reference_lla=[];

%corrections. turn them off one at a time to see the effect they have
cfg.use_clock_correction=true;        %sv clock af0,af1,af2
cfg.use_relativistic_correction=true; %orbit eccentricity
cfg.use_tgd_correction=true;          %total group delay
cfg.use_sagnac_correction=true;       %earth rotation
cfg.use_ionospheric_correction=true;  %Klobuchar

%plots and printing
cfg.make_plots=true;
cfg.verbose=true;

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% things should be setup for searching and tracking from here %
% may need changing if sample rate isn't 8Ms/s                %
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

%number of prns per block. one position solution per block (67Hz)
cfg.prns_per_correlation=15;

%for searching for detectable svs. 5 prns and 6 blocks takes a couple of
%minutes. the writeup used 20 and 4 which is more sensitive for weak svs but
%takes about 10 minutes
cfg.search_prns_per_correlation=5;
cfg.search_number_of_blocks=6;

%2d search range
cfg.max_freq_offset_to_try_in_hz=20000;

%gains for EL prn_nco freq and phase update
cfg.chip_tracking_error_phase_gain=0.25/2;
cfg.chip_tracking_error_freq_gain=(1/2000)*2;

%carrier tracking gains
cfg.carrier_phase_error_gain=0.18/2;
cfg.frequency_offset_gain=0.25*2;%might be a be too big but locks fast

out=run_gps_receiver(cfg);
