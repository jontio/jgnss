function bits = gps_nav_encode_subframes(words,prev_D29D30)
%gps_nav_encode_subframes encodes GPS LNAV words into transmitted bits
%   bits = gps_nav_encode_subframes(words,prev_D29D30)
%   words        Nx24 matrix of data bits (0/1), one row per word, 10 rows
%                per subframe. bits 23 and 24 of words 2 and 10 of every
%                subframe (the "t" bits) are replaced so that D29 and D30 of
%                those words are 0 as the spec says.
%   prev_D29D30  D29 and D30 of the word before the first one
%   bits         row vector of 30*N transmitted bits (D1..D30 for each word)
%
%   Written straight from the IS-GPS-200 parity equations (table 20-XIV) so
%   it can be used to test paritycheck.m which uses a parity check matrix.

if(nargin<2)
    prev_D29D30=[0,0];
end
n_words=size(words,1);
bits=zeros(1,30*n_words);
D29s=prev_D29D30(1);
D30s=prev_D29D30(2);
for w=1:n_words
    d=words(w,:);
    word_in_subframe=mod(w-1,10)+1;
    if((word_in_subframe==2)||(word_in_subframe==10))
        %solve for the t bits so that D29=D30=0
        found=false;
        for t=0:3
            d(23)=bitand(bitshift(t,-1),1);
            d(24)=bitand(t,1);
            D=parity(d,D29s,D30s);
            if((D(5)==0)&&(D(6)==0))
                found=true;
                break;
            end
        end
        assert(found,'couldn''t solve for t bits');
    end
    D=parity(d,D29s,D30s);
    bits((w-1)*30+(1:30))=[mod(d+D30s,2),D];
    D29s=D(5);
    D30s=D(6);
end

end

function D=parity(d,D29s,D30s)
%D25..D30 from IS-GPS-200 table 20-XIV
x=@(idx) mod(sum(d(idx)),2);
D=zeros(1,6);
D(1)=mod(D29s+x([1 2 3 5 6 10 11 12 13 14 17 18 20 23]),2);
D(2)=mod(D30s+x([2 3 4 6 7 11 12 13 14 15 18 19 21 24]),2);
D(3)=mod(D29s+x([1 3 4 5 7 8 12 13 14 15 16 19 20 22]),2);
D(4)=mod(D30s+x([2 4 5 6 8 9 13 14 15 16 17 20 21 23]),2);
D(5)=mod(D30s+x([1 3 5 6 7 9 10 14 15 16 17 18 21 22 24]),2);
D(6)=mod(D29s+x([3 5 6 8 9 10 11 13 15 19 22 23 24]),2);
end
