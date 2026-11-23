# Cuestionario de estudio — Módulo DSP (nuestra solución)

Todas las cifras salen de `dsp/dsp_config.h`, `docs/MEMORIA_DE_CALCULO.md` y `docs/bench_log.txt`.
Orden: de lo que casi seguro preguntan a lo que puede tomarte desprevenido.
Lo marcado con ⚠ es algo que **no** hemos comprobado: dilo así, no lo infles.

---

## A. Lo que casi seguro preguntan

**1. ¿Qué Fs usan y por qué?**
Fs = 8 kHz, Ts = 125 µs. Nyquist = 4 kHz, mayor que el tono más alto (1300 Hz) y que sus armónicos 2.º y 3.º (2600 y 3900 Hz). 8 kHz es además la mitad de costo por segundo que 16 kHz: el presupuesto es 125 µs por muestra y la tubería completa cuesta 287 MAC/muestra.

**2. ¿Cómo garantizan que el muestreo sea determinista?**
El ADC lo dispara su propio divisor de reloj por hardware (48 MHz / 6000 = 8 kHz exactos; `clkdiv = 5999`). La DMA guarda cada muestra en un buffer circular sin intervención de la CPU, así que el software no decide cuándo se muestrea. La línea `[AUD]` del monitor serial imprime `fs` medida y `overruns`; debe dar ≈8000 Hz y 0. ⚠ Esa medición en la placa está pendiente (la Pico no se ha probado con el micrófono).

**3. ¿Qué tonos eligieron y por qué?**
Campo 1 (A) = **1000 Hz**, Campo 2 (B) = **1300 Hz**.
- Separación 300 Hz (el requisito mínimo es 150 Hz).
- Ambos entre 800 y 2500 Hz: lejos del ruido grave de motores y donde las bocinas de celular/laptop no atenúan.
- Ninguno es armónico del otro (1300/1000 no es entero); los armónicos de A (2000, 3000) no caen en la banda de B.
- Caen en bins enteros de Goertzel (pregunta 5).

**4. ¿Qué es k y cuánto vale?**
F = k·Fs/N → k = F·N/Fs. Con N = 320: 1000 Hz → **k = 40**, 1300 Hz → **k = 52**. Resolución ΔF = Fs/N = **25 Hz**. El bloque dura 320/8000 = 40 ms (dentro de 25–40 ms).

**5. ¿Por qué no hay fuga espectral en Goertzel?**
Porque k es entero: en 40 ms caben exactamente 40 ciclos de 1000 Hz y 52 de 1300 Hz. Un tono de 1012 Hz daría k = 40.5 y derramaría energía a los bins vecinos. Aun así aplicamos **ventana Hann** para que el ruido de banda ancha y los tonos no armónicos con la ventana también se filtren bien; por eso la amplitud se corrige con A = 4·|X|/N (2/N de la DFT unilateral, dividido entre 0.5 de la ganancia coherente de Hann).

**6. Explica Goertzel.**
Calcula **un solo** X(k) con un resonador recursivo de 2.º orden:
- por muestra: `v[n] = x[n] + 2cos(ω₀)·v[n−1] − v[n−2]`, con ω₀ = 2πk/N; los estados se reinician a cero en cada ventana y se calculan en `double`;
- al final del bloque: `|X(k)|² = v₁² + v₂² − 2cos(ω₀)·v₁·v₂`.
- 1000 Hz: ω₀ = 2π·40/320 = π/4 → 2cos = √2 ≈ 1.414. 1300 Hz: ω₀ = 2π·52/320 → 2cos ≈ 1.045.

**7. ¿Por qué Goertzel y no FFT para detectar?**
Solo necesitamos 2 frecuencias: 1 MAC por muestra por tono (640 por bloque), memoria de 2 estados por tono. La FFT calcularía todos los bins sin necesidad. La FFT sí la usamos para **diagnóstico** (perfilado espectral, Welch).

**8. ¿Por qué N = 320 si la FFT pide potencia de 2?**
Goertzel funciona con cualquier N; elegimos N = 320 (40 ms) para que 1000 y 1300 Hz sean bins enteros. La FFT de diagnóstico usa N = 2048 (Welch, Hann, 50 % de traslape), ΔF ≈ 3.9 Hz.

**9. ¿Cómo es su FFT?**
Radix-2 iterativa escrita desde cero (`host/bench.cpp`): reordenamiento bit-reverso y etapas de mariposas con twiddles e^(−j2π/len). La PSD de Welch usa ventana Hann y quita la media de cada segmento.

**10. ¿Cómo deciden el comando?** (`dsp_det_update`, REQ-AUD-08)
Todas a la vez:
1. Amplitud de Goertzel > umbral **calibrado** con ruido ambiente: `media + 6σ` (40 bloques = 1.6 s), con piso de 0.01 (el umbral sale de la medición en silencio, no de una constante alta).
2. El otro tono tiene < 50 % de la amplitud del ganador (< 25 % de la energía: el ganador domina ≥ 4× en energía); si no → **ambiguo, se rechaza**.
3. SNR estimado ≥ −10 dB (P_tono / (P_total − P_tono)).
4. Persiste **4 bloques seguidos** (160 ms).
5. Tras un comando, **holdoff** de 38 bloques (~1.5 s) para no repetir.

---

## B. Filtros (aquí es donde más profundizan)

**11. ¿Qué filtros diseñaron?**
Un **FIR multibanda** (1 solo filtro con 2 bandas de paso, tono ± 50 Hz, Hamming, M = 256 → 257 coeficientes) y un **banco IIR** (por tono, Butterworth pasabanda de ancho −3 dB = 100 Hz, 2 biquads por tono, tonos en paralelo). Antes de ambos, un bloqueador de DC `y[n] = x[n] − x[n−1] + 0.995·y[n−1]`. Todo hecho a mano, sin `firwin`/`butter`/`fir1`.

**12. ¿Cómo justifican el orden M = 256?**
- Ventana Hamming → transición Δf ≈ 3.3·Fs/M.
- Cada banda es F ± 50 Hz; entre los tonos queda una brecha g = 300 − 2·50 = **200 Hz**.
- (a) Necesaria: las transiciones no se traslapan, Δf ≤ g → M ≥ 3.3·8000/200 = **132**.
- (b) Deseada: que quede una banda de rechazo real, Δf ≤ g/2 → M ≥ **264**; la potencia de 2 más cercana usada es **256** (Δf ≈ 103 Hz).
- Medido (peor punto entre los tonos): M=132 → 15.7 dB; M=256 → 48.5 dB; M=512 → 55.4 dB. M=512 gana ~7 dB pero duplica costo y retardo.
- Retardo de grupo τ = M/(2Fs) = **16 ms**.
- Dónde verlo: `matlab/explain_order_M.m`, memoria §2, `docs/design_report.txt`.
- Si preguntan "¿por qué no 264?": 256 queda a 3 % de 264; Δf = 103 Hz vs. g/2 = 100 Hz; el rechazo medido ya es 48 dB. Fue un compromiso, no una igualdad exacta.

**13. ¿Por qué ventana Hamming?**
Primer lóbulo lateral ≈ −43 dB y rechazo ~53 dB en banda de rechazo, con transición de 3.3·Fs/M. Hann baja un poco más rápido pero rechaza menos; Blackman rechaza más (~74 dB) con transición más ancha (5.5·Fs/M), que con M=256 empezaría a traslapar las bandas.

**14. ¿Por qué el FIR es de fase lineal y qué cuesta?**
Coeficientes simétricos → fase lineal (no distorsiona la forma del tono), pero retardo constante de M/2 muestras (16 ms). Para detectar tonos el retardo no importa.

**15. Explica REQ-AUD-05 (IIR desde prototipo analógico).**
1. **Prototipo analógico:** Butterworth pasabajas normalizado Ωc = 1 rad/s, polos `exp(jπ(2i+N−1)/2N)`.
2. **LP → BP:** `s → (s² + Ω0²)/(B·s)`, con Ω0² = Ω1·Ω2 y B = Ω2 − Ω1. Cada polo da dos; N=2 → 2 biquads por tono. Para 700 Hz Ω0 ≈ 4501.6 rad/s.
3. **Bilineal con pre-warping:** `s = (2/Ts)(1 − z⁻¹)/(1 + z⁻¹)`, y Ω = (2/Ts)·tan(ω/2) se aplica a las frecuencias de borde *antes* de transformar. Sin pre-warping el centro caería a ~681 Hz; con él, ~698 Hz.
4. **Por qué bilineal y no invarianza al impulso (z = e^{sTs}):** invarianza pliega las colas (aliasing). A 3900 Hz: bilineal −111 dB vs invarianza −54 dB. La bilineal además da ceros en z = ±1 (rechazo total en DC y Nyquist).
5. **Estabilidad:** todos los polos con |z| < 1 (radios ≈ 0.974 y 0.971).
6. Forma de implementación: biquads DF-II, ganancia normalizada a 1 en el tono.
- Dónde verlo: `matlab/design_iir_bandpass.m`, `matlab/explain_iir.m`, memoria §3.

**16. FIR vs IIR: ¿cuál es mejor?**
| | FIR (M=256) | IIR (4 biquads) |
|---|---|---|
| MAC/muestra | 257 | 20 |
| Rechazo entre tonos (1100–1200 Hz) | 56.6 dB | 12.9 dB |
| Rechazo bajas (100–600 Hz) | 68.7 dB | 48.5 dB |
| Fase | lineal | no lineal |
| Ganancia de SNR (entrada 0 dB) | +16.1 dB | +14.3 dB |

El FIR cuesta ~13× más MAC por ~44 dB más de rechazo entre tonos. Para el reto (detectar dos tonos) **ambos funcionan**; el IIR es el que escalaría a más tonos o a un micro más lento.
- ⚠ En la curva de estrés, ninguno es sistemáticamente mejor en el borde (−10 a −12 dB): los resultados cambian entre el simulador en C y el de MATLAB. No afirmes que un filtro detecta mejor sin matizarlo.

**17. ¿Cómo comprobaron que el filtro está bien diseñado?**
Respuestas en frecuencia calculadas (no solo coeficientes), verificación de que el MATLAB y el C dan las mismas respuestas (diferencia < 0.05 dB, `verify_against_c.m`), estabilidad de polos, y el perfilado espectral antes/después (pregunta 21).

---

## C. Ruido, pruebas y resultados

**18. ¿Qué ruido usaron?** (REQ-AUD-03)
AWGN y **NoiseX-92** (`factory1` y `volvo`, remuestreados de 19.98 kHz a 8 kHz con un resampler de sinc ventaneado). Escenarios: AWGN solo, y AWGN + NoiseX. SNR de −15 a +10 dB.

**19. ¿Cuál es el SNR límite de detección?**
Con 200 pruebas por punto (tono de 1 s, ruido ambiente RMS = 0.10): 100 % de acierto hasta −5 dB en AWGN; en −8 dB ~78–95 % (según filtro), en −10 dB ~4–14 % y a −12 dB 0 %. Con AWGN + NoiseX el límite es mejor: 100 % hasta −8 dB, ~77–83 % a −10 dB y ~9–11 % a −12 dB. Falsas alarmas: 0 en 106 s de solo ruido. (El límite en AWGN empeoró ~2–3 dB respecto a la ventana de 50 ms: es el costo de pasar a 40 ms.) Dos tonos de igual amplitud: 0 comandos aceptados de 200 (correcto, es ambiguo).
- ⚠ Es simulación (ADC ideal de 12 bits, ruido de nivel fijo), no medición con el micrófono real.

**20. ¿Qué pasa si suenan A y B a la vez?**
El detector los rechaza por ambigüedad (el segundo tono ≥ 50 % del primero). No se manda nada por CAN.

**21. ¿Qué muestra el perfilado espectral (REQ-AUD-09)?**
Con tono de 1000 Hz y SNR de entrada ≈ 0 dB (mezcla AWGN + factory1 + volvo): ganancia de SNR **+16.1 dB** (FIR) y **+14.3 dB** (IIR), con la ganancia del tono ≈ 0 dB (no atenúan lo que queremos). El pico fuera de banda más fuerte queda a −76.0 dB (FIR) y −40.5 dB (IIR) respecto al tono, contra −12.8 dB sin filtrar (ruido grave de ~20 Hz).

**22. ¿Qué medición de tiempo real tienen?**
En PC (x86, -O2): FIR 231 ns/muestra, IIR 7 ns/muestra, tubería completa 245 ns/muestra (287 MAC, 1240 B de estado, 2.4 kB de coeficientes/ventana en flash/RAM). Presupuesto real en Pico: 125 µs/muestra.
- ⚠ **La columna de la Pico 2 W está sin llenar.** Hay que correr la tecla `b` en el firmware y anotarla. Esto es lo primero que hay que hacer antes de presentar.

**23. ¿Cómo se manda el comando al Zumo?**
Por CAN (MCP2515, 500 kbps, ID `0x102 AUDIO_CMD`). Campo 1 = tono A, campo 2 = tono B. El Zumo debe interpretar ese campo como dirección; ⚠ el manejador del lado Zumo aún no está escrito.

---

## D. Preguntas que pueden agarrarte desprevenido

**24. "¿Tienen filtro antialiasing?"**
No hay filtro analógico. El MAX4466 limita su ancho de banda (producto ganancia–ancho de banda 600 kHz → unos 4.8 kHz con ganancia 125), que queda justo por encima de nuestro Nyquist de 4 kHz, así que **ruido entre 4 y ~5 kHz se pliega** a la banda. Con tonos a 700/1000 Hz y el FIR/IIR eso cae fuera de banda; es una limitación conocida, no un error.

**25. "¿Por qué dice GP29 si el ADC está en GP26–28?"**
GP29 (ADC3) no sale a pines del Pico 2 W y mide VSYS, además de compartir línea con el WiFi. El micrófono va en **GP26 (ADC0, pin 31)** y `MIC_GPIO` ya está en 26.

**26. "¿Usaron librerías?"**
No para el procesamiento: DC-blocker, FIR (sinc + ventana), IIR (prototipo, transformaciones, bilineal), Goertzel, FFT, Welch y resampleo están hechos desde cero. El SDK de Pico solo maneja ADC, DMA, SPI y reloj. MATLAB y la PC sirven únicamente para verificar/graficar.

**27. "¿Por qué una Pico y no una Raspberry Pi?"**
Sin sistema operativo el muestreo es más determinista, y la placa ya forma parte de la arquitectura CAN con el Zumo. Confírmalo con el profesor al inicio.

**28. "¿Qué hace la compuerta de SNR (−10 dB)?"**
Estima P_tono / (P_total − P_tono) y rechaza el bloque si es peor que −10 dB, para no disparar con ruido casual. ⚠ Se sesga si domina ruido de muy baja frecuencia (limitación documentada en la memoria §6).

**29. "¿Cómo calibran el umbral?"**
Los primeros 40 bloques (1.6 s) solo con ruido ambiente: umbral = media + 6σ de la amplitud de cada tono, con piso 0.01. Falsas alarmas observadas: 0.

**30. "¿Qué mejorarían?"**
- Medir en la placa (CPU %, overruns, fs real) y con el micrófono real.
- Filtro antialiasing analógico RC antes del ADC.
- Probar M=512 solo si la banda real del micrófono lo requiere (cuesta el doble).
- Más tonos: pasar a IIR o a Goertzel directo sin filtro previo.

---

## E. Checklist antes de presentar

1. Cablear OUT→GP26 (pin 31), VCC→3V3, GND→GND, con cables cortos y trenzados; dejar la cápsula del micrófono al ras de una abertura de la carcasa (no encerrada).
   Con la línea `[AUD]`, ajustar el potenciómetro de ganancia del MAX4466 viendo `pp` en silencio y con el tono a 1 m, sin que `clip` suba.
2. Correr `b` en la Pico, llenar la tabla de benchmark (memoria §5) y confirmar CPU % < 100 %.
3. Verificar en vivo: `fs ≈ 8000`, `overruns = 0`, y que 700 Hz y 1000 Hz se detectan por separado (campo 1 y campo 2).
4. Probar con ruido (`live_demo` en la PC o un altavoz) y con dos tonos a la vez para mostrar el rechazo.
5. Llevar abiertos: `explain_order_M`, `explain_iir`, `docs/figs/*`, `docs/MEMORIA_DE_CALCULO.md`.
6. Decidir y ensayar quién responde cada bloque (muestreo, filtros, detección, CAN).
