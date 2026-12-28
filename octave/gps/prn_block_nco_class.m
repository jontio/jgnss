classdef prn_block_nco_class < handle
    %prn nco that takes a block at a time of M prns
    %

    properties
        phase;     %current phase in chips for this sample (after calling "next", phase will be for the last sample in the vector)
        frequency; %in chips per ms
        block_len; %block length in samples
        Fs;        %sample rate in Hz
        sv;        %sv number
    end

    properties (GetAccess = public , SetAccess = private)
        prn;
        block;

        zero_phase_crossing_index;
        zero_phase_crossing_fractional;
    end

    properties (GetAccess = private , SetAccess = private)
        last_phase;
        last_sample_crossing_item;
    end

    properties (Constant)
        prn_len=1023;
    end

    methods

        function Reset(obj)
            obj.sv=1;
            obj.Fs=8000000;
            obj.phase=0;
            obj.last_phase=0;
            obj.zero_phase_crossing_index=[];
            obj.last_sample_crossing_item=-inf;
            obj.frequency=obj.prn_len;
            obj.block_len=(obj.Fs/1000)*obj.prn_len/obj.frequency;%1000 as freq is in ms not s
        end

        function obj = prn_block_nco_class()
            obj.Reset();
        end

        function set.sv(obj,value)
            obj.sv=value;
            obj.prn=2*(cacode(value)'-0.5);
        end

        function prn_block=next(obj)

            x=(obj.frequency)*obj.block_len/(obj.Fs/1000);
            a=linspace(0,x,obj.block_len+1)+obj.phase;
            prn_block=obj.prn(mod(floor(a(1:obj.block_len)),obj.prn_len)+1);%1023 here is prn len
            obj.block=prn_block;

            %for prn crossing
            block_phase=mod((a(1:obj.block_len)),obj.prn_len);
            block_phase_delta=block_phase-[obj.last_phase,block_phase(1:end-1)];
            obj.last_phase=block_phase(end);

            obj.zero_phase_crossing_fractional=[];
            obj.zero_phase_crossing_index=[];
            index=find(block_phase_delta<(-obj.prn_len/2));%only interested in +ve crossings of the prn
            for k=1:numel(index)
                delta_samples=index(k)-obj.last_sample_crossing_item;
                obj.last_sample_crossing_item=index(k);
                if(delta_samples>(((obj.Fs/1000)*obj.prn_len/obj.frequency)/2))
%                     fprintf('crossing detected at sample %d of this vector\n',index(k));
                    obj.zero_phase_crossing_index(end+1)=index(k);%integer crossing point
                    obj.zero_phase_crossing_fractional(end+1)=index(k)-block_phase(index(k))/((obj.frequency)/(obj.Fs/1000));%for crossing point with fractional res
                end
            end
            if(numel(index)>0)
                obj.last_sample_crossing_item=index(end)-obj.block_len;
            end

            %points to next sample as phase
            %no mod. if you want mod then do that elsewhere
            obj.phase=a(end);

        end
    end

end
