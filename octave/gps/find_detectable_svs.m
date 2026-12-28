function [svs,svs_corr] = find_detectable_svs(reader,cfg)
%find_detectable_svs brute force 2D search of all 32 GPS PRNs to see which
%satellites are in the recording. Slow, takes a few minutes.
%
%   svs       detectable svs, strongest first
%   svs_corr  the summed correlation for each of the 32 PRNs

% find what svs we can see

Fs=reader.Fs;
prns_per_second=1000;

%number of wanted prns to correlate over
prns_per_correlation=cfg.search_prns_per_correlation;
number_of_blocks=cfg.search_number_of_blocks;

samples_per_prn=Fs/prns_per_second;
samples_per_correlation=samples_per_prn*prns_per_correlation;
assert(cfg.start_sample-1+samples_per_correlation*number_of_blocks<=reader.total_samples,'not enough signal for the search');

% prn nco
prn_nco=prn_block_nco_class();
prn_nco.block_len=samples_per_correlation;
prn_nco.Fs=Fs;
prn_nco.sv=1;
prn_nco.phase=0;
prn_nco.frequency=1023;
%

% 2d search
search_2d=search_2d_for_prn_class();
search_2d.Fs=Fs;
search_2d.max_freq_offset_to_try_in_hz=cfg.max_freq_offset_to_try_in_hz;
search_2d.prn_block=prn_nco.next();
search_2d.prn_len=samples_per_prn;
%

svs_corr=zeros(32,1);
for sv=1:32

    %set sv number to try
    prn_nco.sv=sv;
    prn_nco.phase=0;
    search_2d.prn_block=prn_nco.next();

    %look through a few blocks and add them up.
    %we know we can get a big
    %reduction in corr so this will help
    %to avoid that issue.
    abs_corr_sum=0;
    for m=0:(number_of_blocks-1)
        %get a block of signal
        a_org=reader.read(cfg.start_sample+samples_per_correlation*m,samples_per_correlation);

        %search for signal changing the prn phase given a nominal 1023
        %chips/s chip rate and also the carrier freq
        search_2d.search(a_org);

        abs_corr_sum=abs_corr_sum+search_2d.correlation;
    end

    %print and save corr to array
    fprintf("sv=%d corr=%f\n",sv,abs_corr_sum);
    svs_corr(sv)=abs_corr_sum;
end

%detected signals are the outliers. this is the same as
%svs=find(isoutlier(svs_corr)) (more than 3 scaled median absolute
%deviations from the median) as octave doesn't have isoutlier. (the writeup
%used the max of the 16 weakest plus 3 std which can let through svs that
%are just noise)
ac=-1/(sqrt(2)*erfcinv(3/2));
svs=find((svs_corr-median(svs_corr))>3*ac*median(abs(svs_corr-median(svs_corr))));
%strongest first
[~,idx]=sort(svs_corr(svs),'descend');
svs=svs(idx)';

%for the plot, sort corr in decending order
[svs_corr_sorted,svs_sorted]=sort(svs_corr,'descend');
%we can only see 50% of sv max on earth so use the weakest svs as noise ref
%and remove this from our result.
svs_corr_sorted=svs_corr_sorted-max(svs_corr_sorted(17:end))-3*std(svs_corr_sorted(17:end));
svs_corr_sorted=svs_corr_sorted./svs_corr_sorted(1);

%display the results
if(cfg.make_plots)
    figure;
    plot(svs_sorted,svs_corr_sorted,'o')
    ylim([min(svs_corr_sorted) 1.1]);
    xlim([0 33]);
    grid on;
    xlabel('SV');
    ylabel('Relative correlation');
    title('Relative corellation for detectable svs (above 0 is detectable)');
end

end
