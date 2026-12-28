function all_ok = run_tests(run_end_to_end)
%run_tests tests for the GPS receiver
%   run_tests        runs the quick tests and, if test_signal.wav has been
%                    made, the end to end test
%   run_tests(true)  also makes the synthetic test signal if it isn't there
%                    (about 240MB, takes a few minutes) and runs the end to
%                    end test
%
%   Run from the octave/gps folder or the octave/gps/test folder.

if(nargin<1)
    run_end_to_end=false;
end
here=fileparts(mfilename('fullpath'));
gps_dir=fileparts(here);
addpath(gps_dir);
addpath(here);
if(exist('OCTAVE_VERSION','builtin')~=0)
    pkg load signal
end

results={};

%--cacode against GNSScodegen from the gal folder
gal_dir=fullfile(fileparts(gps_dir),'gal');
if(exist(fullfile(gal_dir,'GNSScodegen.m'),'file'))
    addpath(gal_dir);
    ok=true;
    for sv=1:32
        a=2*cacode(sv)-1;
        b=GNSScodegen(sv,'L1CA');
        ok=ok&&(isequal(a,b)||isequal(a,-b));
    end
    rmpath(gal_dir);
    results(end+1,:)={'cacode matches GNSScodegen for PRN 1..32',ok};
end
c=cacode(1);
results(end+1,:)={'cacode PRN 1 starts with octal 1440',bin2dec(sprintf('%d',c(1:10)))==bin2dec('1100100000')};
results(end+1,:)={'cacode at 8Ms/s is 8000 samples',numel(cacode(7,8e6/1.023e6))==8000};

%--satellite position against the writeup and the IGS SP3 file
satposcalc=satposcalulator_class();
satposcalc.read_nav_file(fullfile(here,'writeup_sv7.20n'));
p=satposcalc.getpos(7,2129,81000,false);
writeup=[-20083290.1736816;-832972.168008;-17274143.7570931];
sp3=[-20083290.238;-832972.552;-17274143.854];
results(end+1,:)={sprintf('SV7 position matches writeup (%.1e m)',norm(p-writeup)),norm(p-writeup)<1e-3};
results(end+1,:)={sprintf('SV7 position within 0.5m of SP3 (%.3f m)',norm(p-sp3)),norm(p-sp3)<0.5};

%--rinex 3 gives the same as rinex 2
f3=[tempname(),'.rnx'];
write_rinex3_copy(f3,satposcalc.ephemerides);
e3=read_rinex_nav(f3);
delete(f3);
results(end+1,:)={'RINEX 3 reader matches RINEX 2 (skipping GLONASS and Galileo records)',(size(e3,1)==1)&&(max(abs(e3-satposcalc.ephemerides)./max(abs(satposcalc.ephemerides),1e-30))<1e-9)};

%--nav data. the SV28 subframe from the writeup
w={'100010110000000101000100','000110100110100000110111','010001000000011100110101','001110010000101110011100','111111010101110000000000','101000010000110010011000','011000110101101110110110','100001011111001000101101','001000010000111111111011','111011001111111111101101'};
words=zeros(10,24);
for k=1:10
    words(k,:)=w{k}-'0';
end
bits=gps_nav_encode_subframes(words,[0,0]);
prev=[0,0];
ok=true;
for k=1:10
    [pok,word]=paritycheck([prev,bits((k-1)*30+(1:30))]);
    ok=ok&&pok&&(word==bin2dec(w{k}));
    prev=bits((k-1)*30+(29:30));
end
results(end+1,:)={'paritycheck passes all words of an encoded subframe',ok};
corrupt=[0,0,bits(1:30)];
corrupt(10)=1-corrupt(10);
results(end+1,:)={'paritycheck fails a word with a flipped bit',~paritycheck(corrupt)};
for inv=[0,1]
    dec=ca_nav_decoder_class();
    dec.verbose=false;
    stream=[0,0,bits];
    if(inv)
        stream=1-stream;
    end
    found=[];
    for k=1:numel(stream)
        dec.update(2*stream(k)-1);
        if(dec.subframe_bad_word_count<10)
            found(end+1,:)=[dec.tow,dec.subframe_id,dec.subframe_bad_word_count,isequal(dec.subframe(2),bin2dec(w{2}))];
        end
    end
    results(end+1,:)={sprintf('decoder finds TOW Sun 22:32:00 subframe 5 (inverted=%d)',inv),isequal(found,[81120,5,0,1])};
end
results(end+1,:)={'gps_tow_to_str(81120) is Sun 22:32:00',strcmp(gps_tow_to_str(81120),'Sun 22:32:00')};

%--klobuchar. at night the delay is c*5ns times the obliquity factor
alpha=satposcalc.alpha_;
beta=satposcalc.beta_;
night=klobuchar(0,0,90,0,7200,alpha,beta);
expected=2.99792458e8*5e-9*(1+16*(0.53-0.5)^3);
results(end+1,:)={sprintf('klobuchar night time zenith delay %.4f m',night),abs(night-expected)<1e-9};
day=klobuchar(-36.8,174.8,30,45,81120+3600*2,alpha,beta);
results(end+1,:)={sprintf('klobuchar day time delay at 30 deg elevation is sensible (%.2f m)',day),(day>2)&&(day<30)};

%--coordinates
[x,y,z]=lla_to_ecef(-36.8485,174.7622,50);
[lat,lon,h]=ecef_to_lla(x,y,z);
results(end+1,:)={'lla to ecef to lla round trip',(abs(lat+36.8485)<1e-9)&&(abs(lon-174.7622)<1e-9)&&(abs(h-50)<1e-4)};
[az,el,r]=ecef_to_aer(x*2,y*2,z*2,-36.8485,174.7622,50);
results(end+1,:)={'ecef_to_aer straight up is 90 deg elevation',abs(el-90)<0.2};
[wk,sow]=gps_time_from_calendar(2020,10,25,22,32,0);
results(end+1,:)={'25 Oct 2020 22:32:00 is week 2129 sow 81120',(wk==2129)&&(sow==81120)};

%--end to end on the synthetic signal
wav=fullfile(here,'test_signal.wav');
if(~exist(wav,'file')&&run_end_to_end)
    make_test_signal(here);
end
if(exist(wav,'file'))
    load(fullfile(here,'test_signal_truth.mat'),'truth');
    cfg.filename=wav;
    cfg.svs=truth.prns;
    cfg.rinex_nav_filename=fullfile(here,'test_signal.20n');
    cfg.gps_week=truth.week;
    cfg.reference_lla=truth.rx_lla;
    cfg.make_plots=false;
    cfg.verbose=false;
    out=run_gps_receiver(cfg);
    for k=1:numel(out.results)
        r=out.results(k);
        idx=find(truth.prns==r.sv);
        trel=(r.sample(:)-1)/truth.Fs;
        tsv_true=truth.t0+trel-interp1(truth.tg,truth.d_code(:,idx),trel);
        err=r.tsv(:)-tsv_true;
        results(end+1,:)={sprintf('sv %d found the subframe with TOW 81006',r.sv),any(r.tows==81006)};
        results(end+1,:)={sprintf('sv %d transmission times correct (%d epochs, mean error %.1f ns, max %.1f ns)',r.sv,numel(err),1e9*mean(err),1e9*max(abs(err))),(numel(err)>50)&&(max(abs(err))<50e-9)};
    end
    d=sqrt(sum(out.sols_enu.^2,2));
    results(end+1,:)={sprintf('%d position solutions, median error %.2f m',size(out.sols,2),median(d)),(size(out.sols,2)>50)&&(median(d)<3)};
else
    fprintf('(no test_signal.wav so skipping the end to end test. run_tests(true) makes it)\n');
end

%--summary
fprintf('\n');
all_ok=true;
for k=1:size(results,1)
    if(results{k,2})
        fprintf('PASS  %s\n',results{k,1});
    else
        fprintf('FAIL  %s\n',results{k,1});
        all_ok=false;
    end
end
if(all_ok)
    fprintf('\nall %d tests passed\n',size(results,1));
else
    fprintf('\nSOME TESTS FAILED\n');
end

end

function write_rinex3_copy(filename,eph)
%writes the ephemeris as a RINEX 3.04 mixed nav file with a GLONASS and a
%Galileo record either side to check they get skipped
e=eph(1,:);
fid=fopen(filename,'w');
fprintf(fid,'%9.2f%11s%-20s%-20s%-20s\n',3.04,'','N: GNSS NAV DATA','M: MIXED','RINEX VERSION / TYPE');
fprintf(fid,'GPSA %s%s%s%s       IONOSPHERIC CORR\n',D12(e(25)),D12(e(26)),D12(e(27)),D12(e(28)));
fprintf(fid,'GPSB %s%s%s%s       IONOSPHERIC CORR\n',D12(e(29)),D12(e(30)),D12(e(31)),D12(e(32)));
fprintf(fid,'%60sEND OF HEADER\n','');
fprintf(fid,'R05 2020 10 25 21 45 00%s%s%s\n',E19(1e-5),E19(0),E19(0));
for k=1:3
    fprintf(fid,'    %s%s%s%s\n',E19(1),E19(2),E19(3),E19(4));
end
fprintf(fid,'G%02d 2020 10 25 21 59 44%s%s%s\n',e(1),E19(e(21)),E19(e(22)),E19(e(23)));
lines=[e(18),e(14),e(3),e(2);e(11),e(4),e(12),e(5);e(17),e(15),e(6),e(16);e(7),e(13),e(8),e(9);e(10),1,e(19),0;2,0,e(24),e(18);72018,4,0,0];
for r=1:7
    fprintf(fid,'    %s%s%s%s\n',E19(lines(r,1)),E19(lines(r,2)),E19(lines(r,3)),E19(lines(r,4)));
end
fprintf(fid,'E11 2020 10 25 22 00 00%s%s%s\n',E19(1e-5),E19(0),E19(0));
for k=1:7
    fprintf(fid,'    %s%s%s%s\n',E19(1),E19(2),E19(3),E19(4));
end
fclose(fid);
end

function s=E19(v)
s=sprintf('%19.12E',v);
end

function s=D12(v)
s=strrep(sprintf('%12.4E',v),'E','D');
end
