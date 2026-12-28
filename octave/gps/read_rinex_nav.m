function ephemerides = read_rinex_nav(filename)
%read_rinex_nav reads GPS ephemerides from a RINEX 2.x or 3.x navigation file
%   (e.g. brdc2990.20n or BRDC00IGS_R_20202990000_01D_MN.rnx). Only GPS
%   records are kept. Each row of the returned matrix is one ephemeris with
%   the columns that satposcalulator_class expects...
%
%    1 svid      2 M0        3 delta n   4 e         5 sqrt(A)
%    6 OMEGA0    7 i0        8 omega     9 OMEGA DOT 10 IDOT
%   11 Cuc      12 Cus      13 Crc      14 Crs      15 Cic
%   16 Cis      17 toe      18 IODE     19 GPS week 20 toc (sec of week)
%   21 af0      22 af1      23 af2      24 TGD
%   25:28 ionosphere alpha0..3 (Klobuchar)   29:32 beta0..3
%
%   The writeup used Meysam Mahooti's read_rinex_nav/parsef/cal2gpstime. This
%   is a rewrite that gives the same columns plus the ION ALPHA/BETA ones.

fid=fopen(filename,'r');
if(fid<0)
    error('can''t open rinex nav file "%s"',filename);
end
cleanup=onCleanup(@() fclose(fid));

%header
version=nan;
alpha=zeros(1,4);
beta=zeros(1,4);
while(true)
    line=fgetl(fid);
    if(~ischar(line))
        error('no END OF HEADER in "%s"',filename);
    end
    label=strtrim(substr_pad(line,61,20));
    switch(label)
        case 'RINEX VERSION / TYPE'
            version=str2double(substr_pad(line,1,9));
        case 'ION ALPHA' %rinex 2
            alpha=parse_d(line,[3,15,27,39],12);
        case 'ION BETA' %rinex 2
            beta=parse_d(line,[3,15,27,39],12);
        case 'IONOSPHERIC CORR' %rinex 3
            if(strcmp(substr_pad(line,1,4),'GPSA'))
                alpha=parse_d(line,[6,18,30,42],12);
            elseif(strcmp(substr_pad(line,1,4),'GPSB'))
                beta=parse_d(line,[6,18,30,42],12);
            end
        case 'END OF HEADER'
            break;
    end
end
assert(~isnan(version),'no RINEX VERSION / TYPE in "%s"',filename);
is_v3=version>=3;

ephemerides=zeros(0,32);
while(true)
    line=fgetl(fid);
    if(~ischar(line))
        break;
    end
    if(isempty(strtrim(line)))
        continue;
    end

    if(is_v3)
        system_char=line(1);
        switch(system_char)
            case 'G'
            case {'R','S'}
                skip_lines(fid,3);%glonass and sbas have 4 line records
                continue;
            otherwise
                skip_lines(fid,7);%galileo, beidou, qzss, irnss have 8 line records
                continue;
        end
        svid=str2double(substr_pad(line,2,2));
        t=sscanf(substr_pad(line,5,19),'%f')';
        clk=parse_d(line,[24,43,62],19);
        col1=5;%first data column on the broadcast orbit lines
    else
        svid=str2double(substr_pad(line,1,2));
        t=sscanf(substr_pad(line,3,20),'%f')';
        if(t(1)<80)
            t(1)=t(1)+2000;
        else
            t(1)=t(1)+1900;
        end
        clk=parse_d(line,[23,42,61],19);
        col1=4;
    end

    %the 7 broadcast orbit lines, 4 values each
    orbit=zeros(7,4);
    for k=1:7
        line=fgetl(fid);
        if(~ischar(line))
            error('truncated record for sv %d in "%s"',svid,filename);
        end
        orbit(k,:)=parse_d(line,col1+[0,19,38,57],19);
    end

    [~,toc]=gps_time_from_calendar(t(1),t(2),t(3),t(4),t(5),t(6));

    eph=zeros(1,32);
    eph(1)=svid;
    eph(2)=orbit(1,4);  %M0
    eph(3)=orbit(1,3);  %delta n
    eph(4)=orbit(2,2);  %e
    eph(5)=orbit(2,4);  %sqrt(A)
    eph(6)=orbit(3,3);  %OMEGA0
    eph(7)=orbit(4,1);  %i0
    eph(8)=orbit(4,3);  %omega
    eph(9)=orbit(4,4);  %OMEGA DOT
    eph(10)=orbit(5,1); %IDOT
    eph(11)=orbit(2,1); %Cuc
    eph(12)=orbit(2,3); %Cus
    eph(13)=orbit(4,2); %Crc
    eph(14)=orbit(1,2); %Crs
    eph(15)=orbit(3,2); %Cic
    eph(16)=orbit(3,4); %Cis
    eph(17)=orbit(3,1); %toe
    eph(18)=orbit(1,1); %IODE
    eph(19)=orbit(5,3); %GPS week (continuous)
    eph(20)=toc;
    eph(21)=clk(1);     %af0
    eph(22)=clk(2);     %af1
    eph(23)=clk(3);     %af2
    eph(24)=orbit(6,3); %TGD
    eph(25:28)=alpha;
    eph(29:32)=beta;
    ephemerides(end+1,:)=eph;
end

assert(size(ephemerides,1)>0,'no GPS ephemerides found in "%s"',filename);

end

function s=substr_pad(line,start,len)
%fixed width field, padded with spaces if the line is short
line=[line,blanks(max(0,start+len-1-numel(line)))];
s=line(start:start+len-1);
end

function v=parse_d(line,starts,len)
%fortran D or E format numbers in fixed width fields. blank fields are 0
v=zeros(1,numel(starts));
for k=1:numel(starts)
    s=strtrim(strrep(strrep(substr_pad(line,starts(k),len),'D','E'),'d','e'));
    if(~isempty(s))
        v(k)=str2double(s);
    end
end
end

function skip_lines(fid,n)
for k=1:n
    fgetl(fid);
end
end
