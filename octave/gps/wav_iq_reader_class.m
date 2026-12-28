classdef wav_iq_reader_class < handle
    %reads blocks of IQ samples from a 16 bit stereo wav file (I left, Q right)
    %as written by SDRuno. Only the requested block is read from disk so
    %recordings of any length can be processed without running out of memory.
    %Values are scaled the same as audioread (int16/32768).

    properties (GetAccess = public , SetAccess = private)
        filename;
        Fs;             %sample rate in Hz
        total_samples;  %number of IQ samples in the file
    end

    properties (GetAccess = private , SetAccess = private)
        data_offset;    %byte offset of the first sample in the file
    end

    methods

        function obj = wav_iq_reader_class(filename)
            obj.filename=filename;
            fid=fopen(filename,'r','ieee-le');
            if(fid<0)
                error('can''t open wav file "%s"',filename);
            end
            cleanup=onCleanup(@() fclose(fid));

            riff=fread(fid,4,'char=>char')';
            fread(fid,1,'uint32');
            wave=fread(fid,4,'char=>char')';
            if(~strcmp(riff,'RIFF')||~strcmp(wave,'WAVE'))
                error('"%s" is not a RIFF WAVE file',filename);
            end

            %walk the chunks looking for "fmt " and "data"
            got_fmt=false;
            obj.data_offset=[];
            while(true)
                id=fread(fid,4,'char=>char')';
                if(numel(id)<4)
                    break;
                end
                len=fread(fid,1,'uint32');
                chunk_start=ftell(fid);
                switch(id)
                    case 'fmt '
                        format_tag=fread(fid,1,'uint16');
                        channels=fread(fid,1,'uint16');
                        obj.Fs=fread(fid,1,'uint32');
                        fread(fid,1,'uint32');%byte rate
                        fread(fid,1,'uint16');%block align
                        bits=fread(fid,1,'uint16');
                        %1 is PCM, 0xFFFE is WAVE_FORMAT_EXTENSIBLE
                        assert((format_tag==1)||(format_tag==65534),'wav file must be PCM');
                        assert(channels==2,'wav file must have 2 channels (I and Q)');
                        assert(bits==16,'wav file must be 16 bits per sample');
                        got_fmt=true;
                    case 'data'
                        obj.data_offset=chunk_start;
                        obj.total_samples=floor(len/4);
                        break;
                end
                %chunks are padded to an even number of bytes
                fseek(fid,chunk_start+len+mod(len,2),'bof');
            end
            assert(got_fmt,'wav file has no fmt chunk');
            assert(~isempty(obj.data_offset),'wav file has no data chunk');

            %some recorders write 0 or 0xFFFFFFFF as the data length while
            %recording, so fall back to the file size
            d=dir(filename);
            samples_in_file=floor((d.bytes-obj.data_offset)/4);
            if((obj.total_samples==0)||(obj.total_samples>samples_in_file))
                obj.total_samples=samples_in_file;
            end
        end

        %first_sample is 1 based. returns a complex column vector
        function y=read(obj,first_sample,n)
            assert(first_sample>=1,'first_sample must be >= 1');
            assert((first_sample+n-1)<=obj.total_samples,'trying to read past the end of the wav file');
            fid=fopen(obj.filename,'r','ieee-le');
            cleanup=onCleanup(@() fclose(fid));
            fseek(fid,obj.data_offset+(first_sample-1)*4,'bof');
            x=fread(fid,[2,n],'int16=>double');
            y=((x(1,:)+1i*x(2,:))/32768).';
        end

    end

end
