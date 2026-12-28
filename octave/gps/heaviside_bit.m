function y = heaviside_bit(x)
%heaviside_bit heaviside step with heaviside(0)=1
%   Same as heaviside(x) after sympref('HeavisideAtOrigin',1) in Matlab, but
%   doesn't need the symbolic package in Octave. Negative numbers map to 0,
%   zero and positive numbers to 1, NaN stays NaN.

y=double(x>=0);
y(isnan(x))=nan;

end
