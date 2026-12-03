// SIMULADOR de la Pico 2 W (NO es hardware): ejecuta la MISMA cadena DSP de ../dsp y reproduce el
// protocolo serial de main.c (comandos c,k,f,i,r,v,h; lineas [CAL], K, ***COMANDO, [AUD]) con un
// microfono sintetico (offset + ruido blanco + tono). Sirve para ensayar capture.py/analyze_capture.py
// y para mostrar el FORMATO de la evidencia. Los numeros que produce son SIMULACION, no mediciones.
// Uso: ./sim_pico --snr 5 --field 1 [--seed 1] [--fast]   (lee comandos de stdin, escribe en stdout)
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cmath>
#include <random>
#include <unistd.h>
#include <poll.h>
extern "C" {
#include "../dsp/dsp_runtime.h"
#include "../dsp/dsp_coeffs.h"
}
static const char *CH[3] = {"SIN FILTRO", "FIR", "IIR"};
int main(int argc, char **argv) {
    double snr = 5, sigma = 0.10; int field = 1; unsigned seed = 1; bool fast = false;
    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "--snr")) snr = atof(argv[++i]);
        else if (!strcmp(argv[i], "--field")) field = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--seed")) seed = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--fast")) fast = true;
    }
    setvbuf(stdout, nullptr, _IOLBF, 0);
    std::mt19937 rng(seed); std::normal_distribution<double> g(0, 1);
    double A = sqrt(2.0 * sigma * sigma * pow(10.0, snr / 10.0));
    dsp_global_init();
    static dsp_pipeline_t pipe; static dsp_detector_t det[3];
    int decide = DSP_CHAIN_FIR, warm = 20; bool capture = false, verbose = false; unsigned long cap_seq = 0;
    long n = 0; bool tone = false; int events[3] = {0, 0, 0};
    auto restart = [&]() {
        for (int c = 0; c < 3; c++) dsp_det_init(&det[c]);
        dsp_pipeline_init(&pipe); warm = 20; tone = false;
        printf("[CAL] calibrando con el ruido ambiente (%d s de calma, sin tonos)...\n", (20 + DSP_CAL_BLOCKS) * DSP_GOERTZEL_N / DSP_FS_HZ);
    };
    printf("\n--- [SIMULADOR] Pico 2 W: modulo DSP de audio (MAX4466 sintetico) ---\n");
    printf("Fs=%d Hz, tonos: campo 1 = %.0f Hz; campo 2 = %.0f Hz;\n", DSP_FS_HZ, dsp_tone_hz[0], dsp_tone_hz[1]);
    printf("CAN NO disponible (simulador): se detecta pero no se envia nada\n");
    restart(); printf("Escribe 'h' para ver los comandos.\n");
    double sumadc = 0; int nadc = 0, mn = 4095, mx = 0; long since = 0;
    for (;;) {
        struct pollfd p = {0, POLLIN, 0};
        while (poll(&p, 1, 0) > 0 && (p.revents & POLLIN)) {
            char ch; if (read(0, &ch, 1) <= 0) return 0;
            switch (ch) {
                case 'c': restart(); break;
                case 'k': capture = !capture; cap_seq = 0;
                    if (capture) { tone = true;   // el "operador" enciende el tono al empezar a grabar
                        printf("K_HDR,seq,pRaw,pFIR,pIIR,rawA1,rawA2,firA1,firA2,iirA1,iirA2,thrRawA1,thrRawA2,thrFirA1,thrFirA2,thrIirA1,thrIirA2\n"); }
                    else { printf("K_OFF\n"); } break;
                case 'r': decide = 0; printf("Decide con: %s\n", CH[0]); break;
                case 'f': decide = 1; printf("Decide con: %s\n", CH[1]); break;
                case 'i': decide = 2; printf("Decide con: %s\n", CH[2]); break;
                case 'v': verbose = !verbose; break;
                case 'b': case 't': printf("[SIM] benchmark/autoprueba solo existen en la placa real.\n"); break;
                case '\n': case '\r': break;
                default: printf("b benchmark | t autoprueba AWGN | c recalibrar | r/f/i decide sin filtro/FIR/IIR | v verbose | k captura CSV\n");
            }
        }
        // un bloque de DSP_GOERTZEL_N muestras = 40 ms de "tiempo real"
        bool done = false;
        for (int k = 0; k < DSP_GOERTZEL_N && !done; k++, n++) {
            double v = 0.03 + sigma * g(rng);
            if (tone) v += A * sin(2 * M_PI * dsp_tone_hz[field - 1] * (double)n / DSP_FS_HZ);
            int adc = (int)lround(2048.0 + v * 2048.0); if (adc < 0) adc = 0; if (adc > 4095) adc = 4095;
            sumadc += adc; nadc++; if (adc < mn) mn = adc; if (adc > mx) mx = adc;
            float x = ((float)adc - 2048.0f) / 2048.0f;
            if (!dsp_pipeline_push(&pipe, x)) continue;
            done = true;
            if (warm > 0) { warm--; continue; }
            for (int c = 0; c < 3; c++) {
                dsp_event_t ev; bool was = !dsp_det_calibrated(&det[c]);
                bool hit = dsp_det_update(&det[c], &pipe.blk[c], &ev);
                if (was && dsp_det_calibrated(&det[c]) && c == decide)
                    printf("[CAL] listo. Umbrales (%s): %.4f @ %.0f Hz, %.4f @ %.0f Hz\n", CH[c], det[c].thr[0], dsp_tone_hz[0], det[c].thr[1], dsp_tone_hz[1]);
                if (!hit) continue; events[c]++;
                if (c == decide) printf("*** COMANDO campo %d (%.0f Hz)  amp=%.3f  SNR~%.1f dB  [%s]\n", ev.field, dsp_tone_hz[ev.field - 1], ev.mag, ev.snr_db, CH[c]);
            }
            if (capture) {
                printf("K,%lu,%.3e,%.3e,%.3e", cap_seq++, pipe.blk[0].p_out, pipe.blk[1].p_out, pipe.blk[2].p_out);
                for (int c = 0; c < 3; c++) printf(",%.5f,%.5f", pipe.blk[c].mag[0], pipe.blk[c].mag[1]);
                for (int c = 0; c < 3; c++) printf(",%.5f,%.5f", det[c].thr[0] > 1e8f ? 0.0f : det[c].thr[0], det[c].thr[1] > 1e8f ? 0.0f : det[c].thr[1]);
                printf("\n");
            }
        }
        since += DSP_GOERTZEL_N;
        if (since >= DSP_FS_HZ) {
            const dsp_block_t *b = &pipe.blk[decide];
            printf("[AUD] [SIM] fs=%.1f Hz  CPU=n/d  DC=%.0f cnt  pp=%d cnt  rms=%.4f  clip=0  overruns=0 | A%.0f=%.4f A%.0f=%.4f thr=%.4f/%.4f | ev S/F/I=%d/%d/%d\n",
                   (double)DSP_FS_HZ, sumadc / nadc, mx - mn, sqrtf(b->p_raw), dsp_tone_hz[0], b->mag[0], dsp_tone_hz[1], b->mag[1],
                   det[decide].thr[0] > 1e8f ? 0.0f : det[decide].thr[0], det[decide].thr[1] > 1e8f ? 0.0f : det[decide].thr[1], events[0], events[1], events[2]);
            since = 0; sumadc = 0; nadc = 0; mn = 4095; mx = 0;
        }
        if (!fast) usleep(40000);
    }
}
