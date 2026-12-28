function truth = make_test_signal(out_dir)
%make_test_signal writes a synthetic L1 C/A recording with a known answer
%   truth = make_test_signal(out_dir)
%
%   Writes into out_dir...
%     test_signal.wav        7.5 s of 8Ms/s 16 bit IQ like an SDRuno recording
%                            (about 240MB) with 6 satellites plus noise
%     test_signal.20n        RINEX 2.11 nav file with their ephemerides
%     test_signal_truth.mat  the true receiver location and transmission times
%
%   The satellites are made from the SV7 ephemeris in the writeup (week 2129,
%   25 Oct 2020) with their orbits shifted so they are spread over the sky of
%   a receiver at the Auckland Sky Tower. Each one has its own clock offset,
%   TGD and signal strength. The signal has proper nav data subframes (TLM,
%   HOW with TOW, parity), the light travel time with earth rotation, the sv
%   clock offset with relativistic and TGD terms, Klobuchar ionospheric delay,
%   Doppler, and an 11kHz tuning offset the same as the SDRuno recordings.

if(nargin<1)
    out_dir=fileparts(mfilename('fullpath'));
end
here=fileparts(mfilename('fullpath'));
addpath(fileparts(here));

c=2.99792458e8;
fL1=1575.42e6;
omegae_dot=7.2921151467e-5;
GM=3.986005e14;
F=-2*sqrt(GM)/c^2;

Fs=8000000;
duration=7.5;               %seconds
week=2129;
t0=80999.5;                 %GPS time of week of the first sample
tuner_offset=11000;         %LO is 11kHz below L1 (cfg.tuner_frequency_offset_for_carrier_aiding=-11000)
rx_lla=[-36.8485,174.7622,50];
[X,Y,Z]=lla_to_ecef(rx_lla(1),rx_lla(2),rx_lla(3));
rx=[X;Y;Z];

%       prn   dM0   dOMEGA0  af0        af1        TGD         C/N0 dB-Hz
sats=[   7    0.0   0.0     -4.009623e-4 -7.844e-12 -1.117587e-8  48;
         8   -0.3  -0.9      2.1e-4      3.2e-12    5.1e-9      44;
        28    0.6  -0.9     -6.5e-5     -1.1e-12   -8.4e-9      47;
        30    0.9  -0.3      5.3e-4      6.0e-12    2.3e-9      43;
         1    0.3   0.6      8.133919e-4 -2.728e-12  5.122e-9    45;
        21   -0.6   0.9     -2.2e-4     -4.0e-12   -1.4e-8      46];
n_sats=size(sats,1);

%ephemerides
base=read_rinex_nav(fullfile(here,'writeup_sv7.20n'));
eph=repmat(base,n_sats,1);
for k=1:n_sats
    eph(k,1)=sats(k,1);
    eph(k,2)=base(2)+sats(k,2);
    eph(k,6)=base(6)+sats(k,3);
    eph(k,21)=sats(k,4);
    eph(k,22)=sats(k,5);
    eph(k,23)=0;
    eph(k,24)=sats(k,6);
end
nav_filename=fullfile(out_dir,'test_signal.20n');
write_rinex2_nav(nav_filename,eph,fullfile(here,'writeup_sv7.20n'));
satpos=satposcalulator_class();
satpos.read_nav_file(nav_filename);

%delays on a grid. tsv(t_rx)=t_rx-d where d is the delay including the sv
%clock offset. linear interpolation is fine at 10ms
tg=(-0.1:0.01:duration+0.1)';
d_code=zeros(numel(tg),n_sats);
d_carrier=zeros(numel(tg),n_sats);
elevations=zeros(1,n_sats);
fprintf('making delays\n');
for k=1:n_sats
    prn=sats(k,1);
    e=eph(k,:);
    for g=1:numel(tg)
        t_rx=t0+tg(g);
        tau=0.075;
        for it=1:5
            t_tx=t_rx-tau;
            S=satpos.getpos(prn,week,t_tx,false);
            gamma=omegae_dot*tau;
            S=[cos(gamma),sin(gamma),0;-sin(gamma),cos(gamma),0;0,0,1]*S;
            tau=norm(S-rx)/c;
        end
        [az,el,~]=ecef_to_aer(S(1),S(2),S(3),rx_lla(1),rx_lla(2),rx_lla(3));
        if(g==1)
            elevations(k)=el;
        end
        iono=klobuchar(rx_lla(1),rx_lla(2),el,az,t_rx,e(25:28),e(29:32))/c;
        %sv clock offset with relativistic and TGD terms
        a=e(5)^2;
        tk=t_tx-e(17);
        M=e(2)+(sqrt(GM/a^3)+e(3))*tk;
        E=M;
        for it=1:30
            E=M+e(4)*sin(E);
        end
        dtsv=e(21)+e(22)*tk+e(23)*tk^2+F*e(4)*e(5)*sin(E)-e(24);
        d_code(g,k)=tau+iono-dtsv;
        d_carrier(g,k)=tau-iono-dtsv;
    end
    fprintf('sv %d elevation %.0f deg, delay %.3f ms\n',prn,elevations(k),1000*d_code(1,k));
end
assert(all(elevations>10),'all test svs should be above the horizon');

%nav data. subframes start on multiples of 6s of sv time. make enough to cover
%the recording
T_ref=6*floor((t0-0.2)/6);
n_subframes=ceil((t0+duration-T_ref)/6)+1;
nav_symbols=zeros(n_sats,n_subframes*300);
rand('seed',1);
for k=1:n_sats
    words=zeros(10*n_subframes,24);
    for sf=1:n_subframes
        sf_start=T_ref+6*(sf-1);
        tow_count=mod(sf_start/6+1,100800);%HOW has the TOW of the next subframe
        subframe_id=mod(sf_start/6,5)+1;
        w=round(rand(10,24));
        w(1,1:8)=[1 0 0 0 1 0 1 1];%TLM preamble
        w(2,1:17)=bitget(tow_count,17:-1:1);
        w(2,18)=0;%alert
        w(2,19)=1;%anti spoof
        w(2,20:22)=bitget(subframe_id,3:-1:1);
        words((sf-1)*10+(1:10),:)=w;
    end
    bits=gps_nav_encode_subframes(words,[0,0]);
    nav_symbols(k,:)=1-2*bits;
end

%amplitudes for the C/N0 with complex noise of unit power
amplitude=sqrt(10.^(sats(:,7)/10)/Fs);

%prns
prns=zeros(n_sats,1023);
for k=1:n_sats
    prns(k,:)=2*cacode(sats(k,1))-1;
end

%write the wav file a chunk at a time
wav_filename=fullfile(out_dir,'test_signal.wav');
total_samples=round(duration*Fs);
fid=fopen(wav_filename,'w','ieee-le');
assert(fid>=0,'can''t write %s',wav_filename);
write_wav_header(fid,Fs,total_samples);
scale=2000;
randn('seed',2);
chunk=Fs/10;
fprintf('writing %s',wav_filename);
for n0=0:chunk:total_samples-1
    N=min(chunk,total_samples-n0);
    trel=(n0+(0:N-1)')/Fs;
    y=(randn(N,1)+1i*randn(N,1))/sqrt(2);
    for k=1:n_sats
        dc=interp1(tg,d_code(:,k),trel);
        dp=interp1(tg,d_carrier(:,k),trel);
        tsv_rel=(t0-T_ref)+trel-dc;
        chip=floor(mod(tsv_rel*1.023e6,1023))+1;
        bit=floor(tsv_rel/0.02)+1;
        phase=mod(-fL1*dp+tuner_offset*trel,1);
        y=y+amplitude(k)*(prns(k,chip)'.*nav_symbols(k,bit)'.*exp(2i*pi*phase));
    end
    x=round(scale*[real(y),imag(y)]');
    x=max(min(x,32767),-32768);
    fwrite(fid,x,'int16');
    fprintf('.');
end
fclose(fid);
fprintf('\n');

truth.week=week;
truth.t0=t0;
truth.Fs=Fs;
truth.rx_lla=rx_lla;
truth.rx_ecef=rx;
truth.prns=sats(:,1)';
truth.tg=tg;
truth.d_code=d_code;
truth.elevations=elevations;
truth.wav_filename=wav_filename;
truth.nav_filename=nav_filename;
save('-mat7-binary',fullfile(out_dir,'test_signal_truth.mat'),'truth');
write_truth_csv(fullfile(out_dir,'test_signal_truth.csv'),truth);

end

function write_truth_csv(filename,truth)
%the truth as text for the C++ tests. tsv=t0+trel-d where trel is the time
%since the first sample and d is interpolated from the grid
fid=fopen(filename,'w');
fprintf(fid,'week,%d\n',truth.week);
fprintf(fid,'t0,%.9f\n',truth.t0);
fprintf(fid,'Fs,%.1f\n',truth.Fs);
fprintf(fid,'rx_lla,%.9f,%.9f,%.4f\n',truth.rx_lla);
fprintf(fid,'prns');fprintf(fid,',%d',truth.prns);fprintf(fid,'\n');
for g=1:numel(truth.tg)
    fprintf(fid,'%.6f',truth.tg(g));
    fprintf(fid,',%.17g',truth.d_code(g,:));
    fprintf(fid,'\n');
end
fclose(fid);
end

function write_wav_header(fid,Fs,total_samples)
data_bytes=total_samples*4;
fwrite(fid,'RIFF','char');
fwrite(fid,36+data_bytes,'uint32');
fwrite(fid,'WAVE','char');
fwrite(fid,'fmt ','char');
fwrite(fid,16,'uint32');
fwrite(fid,1,'uint16');%PCM
fwrite(fid,2,'uint16');%channels
fwrite(fid,Fs,'uint32');
fwrite(fid,Fs*4,'uint32');
fwrite(fid,4,'uint16');
fwrite(fid,16,'uint16');
fwrite(fid,'data','char');
fwrite(fid,data_bytes,'uint32');
end

function write_rinex2_nav(filename,eph,header_from)
%header lines from an existing file then one record per ephemeris row
fid_in=fopen(header_from,'r');
header={};
while(true)
    line=fgetl(fid_in);
    header{end+1}=line;
    if(~isempty(strfind(line,'END OF HEADER')))
        break;
    end
end
fclose(fid_in);
fid=fopen(filename,'w');
for k=1:numel(header)
    fprintf(fid,'%s\n',header{k});
end
for k=1:size(eph,1)
    e=eph(k,:);
    toc=e(20);
    day=floor(toc/86400);
    s=toc-day*86400;
    hh=floor(s/3600);
    mi=floor((s-hh*3600)/60);
    ss=s-hh*3600-mi*60;
    [y,mo,d]=datevec(datenum(1980,1,6)+7*e(19)+day);
    fprintf(fid,'%2d %02d %2d %2d %2d %2d%5.1f%s%s%s\n',e(1),mod(y,100),mo,d,hh,mi,ss,D(e(21)),D(e(22)),D(e(23)));
    lines=[e(18),e(14),e(3),e(2);
           e(11),e(4),e(12),e(5);
           e(17),e(15),e(6),e(16);
           e(7),e(13),e(8),e(9);
           e(10),1,e(19),0;
           2,0,e(24),e(18);
           e(17)-7200,4,0,0];
    for r=1:7
        n=4;
        if(r==7)n=2;end
        fprintf(fid,'   ');
        for col=1:n
            fprintf(fid,'%s',D(lines(r,col)));
        end
        fprintf(fid,'\n');
    end
end
fclose(fid);
end

function s=D(v)
s=strrep(sprintf('%19.12E',v),'E','D');
end
