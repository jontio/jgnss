function g = cacode(sv,fs)
%cacode generates the GPS C/A code (Gold code) for a satellite
%   g = cacode(sv) returns the 1023 chips of the C/A code for PRN sv as a
%   row vector of 0s and 1s.
%   g = cacode(sv,fs) returns the code sampled at fs samples per chip
%   (fs>=1, fractional allowed) using a zero order hold.
%
%   Same interface as the cacode function by Dan Boschen used in the
%   writeup. Written from IS-GPS-200 (G1 and G2 shift registers with the
%   G2 phase selector taps of table 3-Ia).

if(nargin<2)
    fs=1;
end
assert((sv>=1)&&(sv<=32)&&(sv==round(sv)),'sv must be an integer 1..32');
assert(fs>=1,'fs must be 1 or greater');

%G2 phase selector taps for PRNs 1..32
taps=[2 6;3 7;4 8;5 9;1 9;2 10;1 8;2 9;3 10;2 3;3 4;5 6;6 7;7 8;8 9;9 10;
      1 4;2 5;3 6;4 7;5 8;6 9;1 3;4 6;5 7;6 8;7 9;8 10;1 6;2 7;3 8;4 9];

g1=ones(1,10);
g2=ones(1,10);
s=taps(sv,:);
g=zeros(1,1023);
for k=1:1023
    g(k)=xor(g1(10),xor(g2(s(1)),g2(s(2))));
    %G1 = 1+x^3+x^10, G2 = 1+x^2+x^3+x^6+x^8+x^9+x^10
    f1=xor(g1(3),g1(10));
    f2=mod(g2(2)+g2(3)+g2(6)+g2(8)+g2(9)+g2(10),2);
    g1=[f1,g1(1:9)];
    g2=[f2,g2(1:9)];
end

%upsample with a zero order hold
if(fs~=1)
    n=round(1023*fs);
    idx=min(ceil((1:n)/fs),1023);
    g=g(idx);
end

end
