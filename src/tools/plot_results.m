function plot_results(out_dir)
%plot_results plots the CSV files written by gnss_receiver --out DIR
%   plot_results('DIR') makes the same figures as the Octave receiver:
%   for each satellite the PLL output points, carrier frequency offset, AGC
%   and chip tracking error; for Galileo the demod trace mod 25; and if there
%   are position solutions, a birds eye view and the distance from the
%   reference.

if(nargin<1)
    out_dir='.';
end

files=dir(fullfile(out_dir,'track_*.csv'));
for k=1:numel(files)
    name=files(k).name(7:end-4);
    t=csvread(fullfile(out_dir,files(k).name),1,0);
    p=csvread(fullfile(out_dir,['points_' name '.csv']),1,0);
    figure('name',name);
    subplot(2,2,1);
    first=min(25,size(p,1));%you might want to remove the first bit of the signal just to make it clearer
    plot(p(first:end,1),p(first:end,2),'.');
    xlim([-2,2]);
    ylim([-2,2]);
    axis square;
    grid on;
    title([name ' output of PLL']);
    subplot(2,2,2);
    plot(t(:,1),t(:,2));
    grid on;
    title([name ' carrier freq offset']);
    ylabel('Frequency (Hz)');
    xlabel('Time (s)');
    subplot(2,2,3);
    plot(t(:,1),t(:,3));
    grid on;
    title([name ' agc val']);
    xlabel('Time (s)');
    subplot(2,2,4);
    plot(t(:,1),t(:,4));
    grid on;
    title([name ' chip tracking error']);
    xlabel('Time (s)');

    %Galileo bits like gal_test.m
    bits_file=fullfile(out_dir,['bits_' name '.txt']);
    if(exist(bits_file,'file'))
        lines=strsplit(strtrim(fileread(bits_file)),"\n");
        mod_val=25;
        rx_data=zeros(mod_val,numel(lines));
        for n=1:numel(lines)
            rx_data(:,n)=lines{n}(1:mod_val)'-'0'+1.1*(n-1);
        end
        figure('name',[name ' bits']);
        plot([0:mod_val-1],rx_data);
        xlim([0 mod_val-1]);
        ylim([-0.1 size(rx_data,2)*1.1]);
        xlabel(['PRN mod ' num2str(mod_val)]);
        ylabel('Demod trace');
        title(['Demod trace vs ' name ' mod ' num2str(mod_val)]);
    end
end

sol_file=fullfile(out_dir,'solutions.csv');
if(exist(sol_file,'file'))
    s=csvread(sol_file,1,0);
    east=s(:,10);
    north=s(:,11);
    up=s(:,12);
    figure('name','solutions');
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
    plot(s(:,2),sqrt(east.^2+north.^2+up.^2));
    grid on;
    xlabel('Time (s)');
    ylabel('Distance (m)');
    title('Distance from reference');
end

end
