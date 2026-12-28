function [ ok,word ] = paritycheck( bits )
%paritycheck checks gps nav data parity
% ok true if ok
% bits 32 input bits where the first 2 bits are from the previous word
% word the output word inverted if needed

%check is a 32 bit 0,1 vector
assert(((size(bits,1)==32)&&(size(bits,2)==1))||((size(bits,2)==32)&&(size(bits,1)==1)),'needs a 32 bit vector');
tmp=sort(unique(bits));
if (numel(tmp)==1)
    assert(((tmp(1)==0)||(tmp(1)==1)),'needs to be a binary vector or 0s and 1s');
else
    assert((tmp(1)==0)&&(tmp(2)==1)&&(numel(tmp)==2),'needs to be a binary vector or 0s and 1s');
end
bits=bits(:)';

%if D30* then flip data bits
if(bits(2)==1)
    bits(3:26)=1-bits(3:26);
end

%parity check matrix

%D29*,D30*,d1,...,d24,D25,..,D30

PRow1 = [1,0,1,1,1,0,1,1,0,0,0,1,1,1,1,1,0,0,1,1,0,1,0,0,1,0, 1,0,0,0,0,0];
PRow2 = [0,1,0,1,1,1,0,1,1,0,0,0,1,1,1,1,1,0,0,1,1,0,1,0,0,1, 0,1,0,0,0,0];
PRow3 = [1,0,1,0,1,1,1,0,1,1,0,0,0,1,1,1,1,1,0,0,1,1,0,1,0,0, 0,0,1,0,0,0];
PRow4 = [0,1,0,1,0,1,1,1,0,1,1,0,0,0,1,1,1,1,1,0,0,1,1,0,1,0, 0,0,0,1,0,0];
PRow5 = [0,1,1,0,1,0,1,1,1,0,1,1,0,0,0,1,1,1,1,1,0,0,1,1,0,1, 0,0,0,0,1,0];
PRow6 = [1,0,0,0,1,0,1,1,0,1,1,1,1,0,1,0,1,0,0,0,1,0,0,1,1,1, 0,0,0,0,0,1];

PC  = zeros(6,1);
PC(1) = mod(sum(PRow1.*bits),2);
PC(2) = mod(sum(PRow2.*bits),2);
PC(3) = mod(sum(PRow3.*bits),2);
PC(4) = mod(sum(PRow4.*bits),2);
PC(5) = mod(sum(PRow5.*bits),2);
PC(6) = mod(sum(PRow6.*bits),2);

if(sum(PC)==0)
    ok=true;
else
    ok=false;
end

word=bits_to_n_bit_integers(bits(3:26),24,"big");

end

function [ uD10 ] = bits_to_n_bit_integers( A, n,endian)
%bits_to_n_bit_integers
%Turns a vector of bits in A into a vector of n bits long numbers.
%big endian means the first bit is the most significant.
%(the writeup version used bi2de from the communications package. this does
%the same thing without needing it)

switch(endian)
    case 'big'
    case 'little'
        A=reshape(flip(reshape(A(:)',n,[]),1),1,[]);
    otherwise
        error('set either big or small endian');
end

A=A(:)';
%make sure there is multiple of n
while ~(mod(numel(A),n) == 0)
    A = [0,A];
end
K = reshape(A, [n, numel(A)/n])';
uD10 = K*(2.^(n-1:-1:0))';

end
