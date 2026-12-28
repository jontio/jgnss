function [sols,solution_epoch,solution_svs] = solve_positions(results_for_ls_solving,satposcalc,cfg)
%solve_positions least squares position solution for every epoch that has at
%least 4 satellites with a resolved transmission time
%
%   results_for_ls_solving  array of structs from track_sv (one per sv)
%   satposcalc              satposcalulator_class with the nav file loaded
%   cfg.gps_week            GPS week of the recording
%   cfg.use_sagnac_correction       rotate svs for earth rotation
%   cfg.use_ionospheric_correction  Klobuchar model
%
%   sols            4xN [x;y;z;c*user clock bias] ECEF (m)
%   solution_epoch  epoch (block number) of each solution
%   solution_svs    cell array of the svs used for each solution

c = 2.99792458e8;%speed of light m/s
omegae_dot = 7.2921151467e-5; % earth's rotation rate (rad/sec)
weekreq=cfg.gps_week;

svs=[results_for_ls_solving.sv];

%find min and max epochs
min_block=inf;
max_block=-inf;
for sv_index=1:numel(svs)
    if(isempty(results_for_ls_solving(sv_index).block))continue;end
    minb=min(results_for_ls_solving(sv_index).block);
    maxb=max(results_for_ls_solving(sv_index).block);
    if(minb<min_block)min_block=minb;end
    if(maxb>max_block)max_block=maxb;end
end

%run through each epoch one at a time solving for position
sols=zeros(4,0);
solution_epoch=[];
solution_svs={};
for epoch=min_block:max_block
    %find all svs that have this epoch
    lssv=[];
    lsrho=[];
    lstsv=[];
    for sv_index=1:numel(svs)
        idx=find(results_for_ls_solving(sv_index).block==epoch);
        if(isempty(idx))continue;end

        lssv(end+1)=results_for_ls_solving(sv_index).sv;
        lsrho(end+1)=results_for_ls_solving(sv_index).ftsv(idx);
        lstsv(end+1)=results_for_ls_solving(sv_index).tsv(idx);
    end
    %we need at least 4 svs per epoch to solve
    if(numel(lssv)<4)continue;end

    %create rho from ftsv by moving hands to bottom of clock, mod by 1 then multiply by -c
    shift_val=lsrho(1);
    for sv_index=1:numel(lssv)
        lsrho(sv_index)=-c*mod(lsrho(sv_index)-shift_val+0.5,1);%no local prn
    end

    %fill in sv locations and make rho corrections
    lsS=zeros(numel(lssv),3);
    for sv_index=1:numel(lssv)
        sv=lssv(sv_index);
        rho=lsrho(sv_index);
        tsv=lstsv(sv_index);
        satposcalc.getpos(sv,weekreq,tsv,true);
        lsS(sv_index,:)=satposcalc.ECEF';
        lsrho(sv_index)=rho+c*satposcalc.sv_clock_bias;%pseudorange correction
    end

    guessed_sol=ls_solve(lsS,lsrho',[0;0;0;0],cfg.use_sagnac_correction,c,omegae_dot);

    %ion estimate using the solution without it as the approx receiver position
    if(cfg.use_ionospheric_correction)
        [lat,lon,h]=ecef_to_lla(guessed_sol(1),guessed_sol(2),guessed_sol(3));
        for sv_index=1:numel(lssv)
            satposcalc.getpos(lssv(sv_index),weekreq,lstsv(sv_index),true);
            [azimuth,elev,~]=ecef_to_aer(lsS(sv_index,1),lsS(sv_index,2),lsS(sv_index,3),lat,lon,h);
            Ion_estimate=klobuchar(lat,lon,elev,azimuth,lstsv(sv_index),satposcalc.alpha_,satposcalc.beta_);
            lsrho(sv_index)=lsrho(sv_index)-Ion_estimate;
        end
        guessed_sol=ls_solve(lsS,lsrho',guessed_sol,cfg.use_sagnac_correction,c,omegae_dot);
    end

    sols(:,end+1)=guessed_sol;
    solution_epoch(end+1)=epoch;
    solution_svs{end+1}=lssv;
end

end

function guessed_sol=ls_solve(lsS_org,rho_measured,guessed_sol,use_sagnac,c,omegae_dot)

nsv=size(lsS_org,1);
lsS=lsS_org;
A=zeros(nsv,4);
rho_expected=zeros(nsv,1);
for k=1:10

    %rotate svs back for earth rotation while svs are transmitting
    if(use_sagnac)
        for sv_index=1:nsv
            propagation_distance_in_meters=norm((lsS_org(sv_index,:)'-guessed_sol(1:3))');
            gamma=omegae_dot*propagation_distance_in_meters/c;
            rotate3d=[...
                cos(gamma),sin(gamma),0;...
                -sin(gamma),cos(gamma),0;...
                0,0,1;...
                ];
            lsS(sv_index,:)=(rotate3d*lsS_org(sv_index,:)')';
        end
    end

    %create A
    for sv_index=1:nsv
        A(sv_index,:)=[(lsS(sv_index,:)'-guessed_sol(1:3))'/norm(lsS(sv_index,:)'-guessed_sol(1:3)),-1];
    end

    %create rho
    for sv_index=1:nsv
        rho_expected(sv_index)=(norm(guessed_sol(1:3)-lsS(sv_index,:)')+guessed_sol(4));
    end

    %calc expected rho
    delta_rho=rho_expected-rho_measured;

    %this is least squares
    %solve for delta_x --> A*delta_x=delta_rho
    delta_x=A\delta_rho;

    %update guessed_sol as we just solved for delta_X
    guessed_sol=guessed_sol+delta_x;

end

end
