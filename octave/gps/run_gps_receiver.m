function out = run_gps_receiver(cfg)
%run_gps_receiver runs the legacy GPS receiver on a wav recording
%   out = run_gps_receiver(cfg)
%   See gps_receiver.m for the settings in cfg. Any missing settings get
%   their default values.
%
%   out.svs               svs that were tracked
%   out.results           per sv transmission times (see track_sv)
%   out.logs              per sv tracking logs
%   out.sols              4xN ECEF solutions [x;y;z;c*clock bias]
%   out.solution_epoch    epoch of each solution
%   out.sols_lla          Nx3 latitude, longitude, height of each solution
%   out.sols_enu          Nx3 east, north, up relative to the reference location
%   out.reference_lla     the reference location used for out.sols_enu

cfg=default_settings(cfg);
c = 2.99792458e8;%speed of light m/s

%butter for the FLL loop filter
if(exist('OCTAVE_VERSION','builtin')~=0)
    try
        pkg load signal
    catch
        error(['the Octave signal package is needed. install it with\n' ...
               '  pkg install -forge signal\nfrom the Octave prompt or on Ubuntu/WSL with\n' ...
               '  sudo apt install octave-signal'],[]);
    end
end

out=struct();
out.svs=[];
out.results=[];
out.logs={};
out.sols=zeros(4,0);
out.solution_epoch=[];
out.sols_lla=zeros(0,3);
out.sols_enu=zeros(0,3);
out.reference_lla=[];

%read iq samples from wav file and get samplerate
reader=wav_iq_reader_class(cfg.filename);
Fs=reader.Fs;
cfg.start_sample=1+round(cfg.wav_file_offset_in_seconds*Fs);
samples_left=reader.total_samples-cfg.start_sample+1;
cfg.number_of_samples=min(samples_left,round(cfg.amount_of_wav_file_to_use_in_seconds*Fs));
assert(cfg.number_of_samples>0,'wav_file_offset_in_seconds is past the end of the recording');
fprintf('--------------------\n');
fprintf('file %s\n',cfg.filename);
fprintf('sample rate %g Hz, using %.3f s starting at %.3f s\n',Fs,cfg.number_of_samples/Fs,(cfg.start_sample-1)/Fs);
if(Fs~=8000000)
    fprintf('warning: only tested with 8Ms/s recordings\n');
end

%what svs to use
svs=cfg.svs;
if(cfg.search_for_detectable)
    fprintf('--searching all 32 PRNs for detectable svs. this is slow--\n');
    svs=find_detectable_svs(reader,cfg);
    fprintf('svs are the following. copy this into the script\n');
    fprintf('svs=[ ');fprintf('%d ',svs);fprintf('];\n');
    if(cfg.stop_once_search_for_detectable_finished)
        out.svs=svs;
        return;
    end
end
assert(~isempty(svs),'no svs to track');
out.svs=svs;

%track each sv. all this code is just for one satellite so it gets repeated
%for every one
for sv_index=1:numel(svs)
    sv=svs(sv_index);
    fprintf('--------------------\n');
    fprintf('tracking sv %d (%d of %d)\n',sv,sv_index,numel(svs));
    tic;
    [results,logs]=track_sv(reader,sv,cfg);
    fprintf('sv %d: %d subframes found, %d epochs with a transmission time (%.1fs)\n',sv,numel(results.tows),numel(results.block),toc);
    results_for_ls_solving(sv_index)=results;
    out.logs{sv_index}=logs;
    if(cfg.make_plots)
        plot_tracking(sv,logs);
    end
end
out.results=results_for_ls_solving;

%position solutions
fprintf('--------------------\n');
if(isempty(cfg.rinex_nav_filename))
    fprintf('no rinex_nav_filename set so not calculating position solutions\n');
    return;
end
number_of_svs_with_time=sum(arrayfun(@(r) numel(r.block)>0,results_for_ls_solving));
if(number_of_svs_with_time<4)
    fprintf('only %d svs have a transmission time (need a subframe from at least 4 svs) so no position solutions.\n',number_of_svs_with_time);
    fprintf('a subframe is sent every 6 seconds so you need a recording of at least 7 to 12 seconds\n');
    return;
end

satposcalc=satposcalulator_class();
satposcalc.read_nav_file(cfg.rinex_nav_filename);
satposcalc.use_clock_correction=cfg.use_clock_correction;
satposcalc.use_relativistic_correction=cfg.use_relativistic_correction;
satposcalc.use_tgd_correction=cfg.use_tgd_correction;

cfg.gps_week=find_gps_week(cfg,satposcalc);
fprintf('using GPS week %d\n',cfg.gps_week);

[sols,solution_epoch]=solve_positions(results_for_ls_solving,satposcalc,cfg);
out.sols=sols;
out.solution_epoch=solution_epoch;
if(isempty(sols))
    fprintf('no epochs with 4 or more svs so no position solutions\n');
    return;
end
[lat,lon,h]=ecef_to_lla(sols(1,:)',sols(2,:)',sols(3,:)');
out.sols_lla=[lat,lon,h];

%calc neu sols rel to reference location
if(isempty(cfg.reference_lla))
    out.reference_lla=[median(lat),median(lon),median(h)];
    fprintf('no reference_lla so using the median solution as the reference\n');
else
    out.reference_lla=cfg.reference_lla;
end
[east,north,up]=ecef_to_enu(sols(1,:)',sols(2,:)',sols(3,:)',out.reference_lla(1),out.reference_lla(2),out.reference_lla(3));
out.sols_enu=[east,north,up];

distance=sqrt(east.^2+north.^2+up.^2);
fprintf('%d position solutions\n',size(sols,2));
fprintf('median solution lat=%.7f lon=%.7f height=%.1fm\n',median(lat),median(lon),median(h));
fprintf('std east=%.1fm north=%.1fm up=%.1fm\n',std(east),std(north),std(up));
fprintf('solution standard deviation %.1fm\n',sqrt(std(east)^2+std(north)^2+std(up)^2));
fprintf('median offset from reference east=%.1fm north=%.1fm up=%.1fm\n',median(east),median(north),median(up));
fprintf('median solution distance from reference %.1fm\n',median(distance));

if(cfg.make_plots)
    epoch_time=solution_epoch*cfg.prns_per_correlation/1000;
    figure;
    subplot(1,2,1);
    plot(east,north,'.');
    hold on;
    plot(0,0,'r+','markersize',20,'linewidth',2);
    hold off;
    axis equal;
    grid on;
    xlabel('East (m)');
    ylabel('North (m)');
    title('Position solutions relative to reference');
    subplot(1,2,2);
    plot(epoch_time,distance);
    grid on;
    xlabel('Time (s)');
    ylabel('Distance (m)');
    title('Distance from reference');
end

end

function week=find_gps_week(cfg,satposcalc)
%the week number isn't in the subframes we decode so it has to come from
%somewhere else. use the setting, else the date in an SDRuno filename
%(SDRuno_20201025_223133Z_1575409kHz.wav), else the most common week in the
%nav file
if(~isempty(cfg.gps_week))
    week=cfg.gps_week;
    return;
end
[~,name]=fileparts(cfg.filename);
tok=regexp(name,'(\d{8})_(\d{6})Z','tokens','once');
if(~isempty(tok))
    d=sscanf(tok{1},'%4d%2d%2d');
    t=sscanf(tok{2},'%2d%2d%2d');
    %filename is UTC. GPS is 18s ahead but that only matters at the week boundary
    [week,~]=gps_time_from_calendar(d(1),d(2),d(3),t(1),t(2),t(3)+18);
    fprintf('GPS week from the wav filename date\n');
    return;
end
week=mode(satposcalc.ephemerides(:,19));
fprintf('GPS week from the nav file\n');
end

function plot_tracking(sv,logs)
figure;
subplot(2,2,1);
points=logs.prn_points(min(25,numel(logs.prn_points)):end);%you might want to remove the first bit of the signal just to make it clearer
plot(real(points),imag(points),'.');
xlim([-2,2]);
ylim([-2,2]);
axis square;
grid on;
title(['PRN ' num2str(sv) ' output of PLL']);
subplot(2,2,2);
plot(logs.time,logs.freq_offset);
grid on;
title(['PRN ' num2str(sv) ' carrier freq offset']);
ylabel('Frequency (Hz)');
xlabel('Time (s)');
subplot(2,2,3);
plot(logs.time,logs.agc);
grid on;
title(['PRN ' num2str(sv) ' agc val']);
xlabel('Time (s)');
subplot(2,2,4);
plot(logs.time,logs.chip_tracking_error);
grid on;
title(['PRN ' num2str(sv) ' chip tracking error']);
xlabel('Time (s)');
drawnow;
end

function cfg=default_settings(cfg)
d.filename='../gal/demo.wav';
d.amount_of_wav_file_to_use_in_seconds=inf;
d.wav_file_offset_in_seconds=0;
d.tuner_frequency_offset_for_carrier_aiding=-11000;
d.use_carrier_aiding=true;
d.search_for_detectable=false;
d.stop_once_search_for_detectable_finished=false;
d.search_prns_per_correlation=5;
d.search_number_of_blocks=6;
d.svs=[12 6 17 19 3 14 28 24 2];
d.prns_per_correlation=15;
d.max_freq_offset_to_try_in_hz=20000;
d.chip_tracking_error_phase_gain=0.25/2;
d.chip_tracking_error_freq_gain=(1/2000)*2;
d.carrier_phase_error_gain=0.18/2;
d.frequency_offset_gain=0.25*2;
d.rinex_nav_filename='';
d.gps_week=[];
d.reference_lla=[];
d.use_clock_correction=true;
d.use_relativistic_correction=true;
d.use_tgd_correction=true;
d.use_sagnac_correction=true;
d.use_ionospheric_correction=true;
d.make_plots=true;
d.verbose=true;
f=fieldnames(d);
for k=1:numel(f)
    if(~isfield(cfg,f{k}))
        cfg.(f{k})=d.(f{k});
    end
end
end
