function P = dsp_params()
%DSP_PARAMS  Parametros de la Revision 1, leidos de ../src/dsp_config.h.
    here = fileparts(mfilename('fullpath'));
    txt  = fileread(fullfile(here, '..', 'src', 'dsp_config.h'));
    num  = @(name) str2double(regexp(txt, ['#define\s+' name '\s+\(?\s*(-?[0-9.]+)f?'], 'tokens', 'once'));
    P.Fs    = num('DSP_FS_HZ');
    tok     = regexp(txt, 'DSP_TONE_HZ_INIT\s*\{([^}]*)\}', 'tokens', 'once');
    P.tones = str2double(strsplit(strtrim(tok{1}), ','));
    P.N     = num('DSP_GOERTZEL_N');
end
