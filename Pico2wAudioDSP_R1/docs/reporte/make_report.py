# -*- coding: utf-8 -*-
"""Genera docs/Reporte_Avance1_DSP.pdf (formato del 'Avance de Reto: Entrega 2')."""
import os
from PIL import Image as PI
from reportlab.lib.pagesizes import letter
from reportlab.lib.units import inch
from reportlab.lib import colors
from reportlab.lib.styles import ParagraphStyle
from reportlab.lib.enums import TA_CENTER, TA_JUSTIFY, TA_LEFT
from reportlab.platypus import (BaseDocTemplate, PageTemplate, Frame, Paragraph, Spacer, Table, TableStyle,
                                Image, Preformatted, PageBreak, KeepTogether, NextPageTemplate, CondPageBreak)
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "..", "Reporte_Avance1_DSP.pdf")
L = "/usr/share/fonts/truetype/liberation/"
for n, f in [("TR", "LiberationSerif-Regular.ttf"), ("TR-B", "LiberationSerif-Bold.ttf"), ("TR-I", "LiberationSerif-Italic.ttf"),
             ("TR-BI", "LiberationSerif-BoldItalic.ttf")]:
    pdfmetrics.registerFont(TTFont(n, L + f))
pdfmetrics.registerFont(TTFont("MONO", "/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf"))
pdfmetrics.registerFontFamily("TR", normal="TR", bold="TR-B", italic="TR-I", boldItalic="TR-BI")

CODE_TITLE = "DSPFirstReview_AD26"   # nombre del entregable (cambiar aqui si el profesor pide otro)
DATE = "22 nov 2026"
TEAM = ["Jorge Luis Lopez Garcia - A01247379", "Diego Armando Fondón Gómez - A01199394", "Fernando Gutiérrez Karam - A01736022",
        "Erik Sebastián Arratia Rodríguez - A01234868", "Emiliano Mendez Jiménez - A01384447"]
FIRST = ["Jorge López", "Diego Fondón", "Fernando Gutiérrez", "Erik Arratia", "Emiliano Méndez"]

body = ParagraphStyle("body", fontName="TR", fontSize=11, leading=15, alignment=TA_JUSTIFY, spaceAfter=7)
bodyL = ParagraphStyle("bodyL", parent=body, alignment=TA_LEFT)
head = ParagraphStyle("head", fontName="TR-B", fontSize=11.5, leading=15, spaceBefore=10, spaceAfter=6, keepWithNext=1)
sub = ParagraphStyle("sub", fontName="TR-B", fontSize=11, leading=14, spaceBefore=4, spaceAfter=4, keepWithNext=1)
titl = ParagraphStyle("titl", fontName="TR-B", fontSize=14, leading=17, spaceAfter=0)
tsub = ParagraphStyle("tsub", fontName="TR-B", fontSize=10, leading=12)
tsub2 = ParagraphStyle("tsub2", fontName="TR-I", fontSize=9.5, leading=12, spaceAfter=10)
cap = ParagraphStyle("cap", fontName="TR-I", fontSize=9.5, leading=12, alignment=TA_CENTER, spaceBefore=3, spaceAfter=10)
cell = ParagraphStyle("cell", fontName="TR", fontSize=9.5, leading=12, alignment=TA_LEFT)
cellB = ParagraphStyle("cellB", parent=cell, fontName="TR-B", alignment=TA_CENTER)
cellC = ParagraphStyle("cellC", parent=cell, alignment=TA_CENTER)
codeS = ParagraphStyle("code", fontName="MONO", fontSize=7.6, leading=9.6)
codeL = ParagraphStyle("codeL", fontName="MONO", fontSize=7, leading=9, textColor=colors.HexColor("#555555"))
cov = ParagraphStyle("cov", fontName="TR", fontSize=12, leading=17, alignment=TA_CENTER)
covB = ParagraphStyle("covB", parent=cov, fontName="TR-B")

def P(t, s=body): return Paragraph(t, s)
def H(t): return Paragraph(t, head)
def SH(t): return Paragraph(t, sub)
def code(txt, lang="C/C++"):
    t = Table([[Paragraph(lang, codeL)], [Preformatted(txt.strip("\n"), codeS)]], colWidths=[6.5 * inch])
    t.setStyle(TableStyle([("BACKGROUND", (0, 0), (-1, -1), colors.HexColor("#f1f3f4")), ("LEFTPADDING", (0, 0), (-1, -1), 8),
                           ("TOPPADDING", (0, 0), (-1, -1), 3), ("BOTTOMPADDING", (0, 0), (-1, -1), 4)]))
    return [t, Spacer(1, 8)]
def fig(path, width, caption=None, maxh=None):
    w, h = PI.open(path).size; W = width * inch; Hh = W * h / w
    if maxh and Hh > maxh * inch: Hh = maxh * inch; W = Hh * w / h
    im = Image(path, W, Hh); im.hAlign = "CENTER"
    out = [im]
    if caption: out.append(P(caption, cap))
    return [KeepTogether(out)]
def eq(name, scale=0.36, note=None):
    scale = scale * 2.0
    path = os.path.join(HERE, "eq", name + ".png"); w, h = PI.open(path).size
    im = Image(path, w * scale * 72 / 300, h * scale * 72 / 300 * 1.0); im.hAlign = "CENTER"
    return [Spacer(1, 2), im, Spacer(1, 6)]
def table(rows, widths, header=True, center_cols=()):
    data = []
    for i, r in enumerate(rows):
        data.append([Paragraph(str(c), cellB if (header and i == 0) else (cellC if j in center_cols else cell)) for j, c in enumerate(r)])
    t = Table(data, colWidths=[w * inch for w in widths], repeatRows=1 if header else 0)
    st = [("GRID", (0, 0), (-1, -1), 0.6, colors.black), ("VALIGN", (0, 0), (-1, -1), "MIDDLE"), ("TOPPADDING", (0, 0), (-1, -1), 3),
          ("BOTTOMPADDING", (0, 0), (-1, -1), 3)]
    if header: st.append(("BACKGROUND", (0, 0), (-1, 0), colors.HexColor("#e8edf5")))
    t.setStyle(TableStyle(st)); t.hAlign = "CENTER"
    return [KeepTogether([t]), Spacer(1, 10)]

# ---------------------------------------------------------------- paginas
def on_page(c, d):
    if d.page > 1:
        c.setFont("TR", 10); c.drawRightString(letter[0] - 0.9 * inch, letter[1] - 0.55 * inch, str(d.page - 1))

doc = BaseDocTemplate(OUT, pagesize=letter, leftMargin=1 * inch, rightMargin=1 * inch, topMargin=0.9 * inch, bottomMargin=0.9 * inch,
                      title="Avance de Reto: Módulo DSP — Avance 1", author="TE2004B Grupo 601")
doc.addPageTemplates([PageTemplate(id="p", frames=[Frame(doc.leftMargin, doc.bottomMargin, doc.width, doc.height, id="f")], onPage=on_page)])
S = []

# ---- portada
logo = Image(os.path.join(HERE, "assets", "logo_tec.png"), 2.3 * inch, 2.3 * inch); logo.hAlign = "CENTER"
S += [Spacer(1, 20), P("<b>Instituto Tecnológico y de Estudios Superiores de Monterrey<br/>Campus Mty</b>", cov), Spacer(1, 24), logo, Spacer(1, 26),
      P("<b><u>Diseño de sistemas embebidos avanzados</u></b>", cov), Spacer(1, 10), P(f"<b>{CODE_TITLE}</b>", cov),
      P("Módulo DSP de audio — Avance 1", cov), Spacer(1, 18)]
for m in TEAM: S.append(P(m, cov))
S += [Spacer(1, 30), P("TE2004B - Profesor Alfredo Esquivel Jaramillo", cov), Spacer(1, 8), P("<b>Grupo 601</b>", cov), Spacer(1, 70), P(DATE, cov), PageBreak()]

# ---- encabezado
S += [P(CODE_TITLE, titl), P("Diseño de sistemas embebidos avanzados", tsub), P("Tecnológico de Monterrey, Departamento de Ingeniería y Ciencias", tsub2)]
S += [P("Este reporte documenta el <b>Avance 1</b> del módulo DSP de audio y acompaña al proyecto <font name='MONO' size='9'>Pico2wAudioDSP_R1</font> "
        "que se carga en la Raspberry Pi Pico 2 W. El alcance es la infraestructura base: estructura del proyecto, adquisición determinista, mapeo de tonos, "
        "algoritmo de Goertzel y diagnóstico por FFT. Los algoritmos de Goertzel y FFT siguen la formulación de Tan y Jiang (2013), el texto de referencia del curso, con las páginas y ecuaciones indicadas en cada inciso. Por indicación del avance, <b>no incluye</b> inyección de ruido (REQ-AUD-03) ni filtros FIR/IIR "
        "(REQ-AUD-04 y REQ-AUD-05). Los resultados presentados provienen de pruebas en PC y de una <b>simulación del canal del micrófono</b> que ejecutan el mismo código fuente que corre en la Pico; "
        "<b>no se han realizado aún mediciones físicas con el MAX4466</b> en la placa, y su validación se lista en el inciso i).")]

# ---- a) contexto
S += [H("a) Diagrama de contexto actualizado (Documentación)."),
      P("El módulo recibe sonido ambiente a través del micrófono MAX4466, lo digitaliza y calcula la energía en dos tonos de comando y el espectro completo. "
        "Nosotros lo supervisamos por USB. El enlace CAN hacia el Zumo 2040 (ID 0x102) queda fuera de este avance y se muestra punteado.")]
S += fig(os.path.join(HERE, "diagrams", "context.png"), 6.5, "Diagrama de contexto del módulo DSP en el Avance 1.")

# ---- b) requerimientos
S += [H("b) Tabla de requerimientos actualizada (Documentación).")]
rows = [["ID", "Requerimiento", "Implementación", "Evidencia"],
        ["REQ-AUD-02", "Lectura determinista de la señal del micrófono", "ADC con reloj dividido por hardware (Fs = 8 kHz) y DMA a buffer circular de 2048 muestras", "Inciso d); <font name='MONO' size='8'>audio_input.c</font>; línea [AUD]"],
        ["REQ-AUD-01", "Tonos de comando separados al menos 150 Hz", "Campo 1 = 1000 Hz, campo 2 = 1300 Hz; separación 300 Hz; k = 40 y 52 (enteros)", "Inciso e); prueba en PC"],
        ["REQ-AUD-07", "Energía espectral con Goertzel", "Goertzel por bloque de N = 320 (40 ms), ventana Hanning (Ec. 4.32), recursión en doble precisión", "Inciso f); prueba en PC"],
        ["REQ-AUD-09", "Diagnóstico espectral (FFT)", "FFT radix-2 propia de 1024 puntos, ventana Hanning, salida en dBFS y visor en PC", "Inciso g); prueba en PC"],
        ["REQ-AUD-03", "Ruido AWGN y NoiseX-92", "<b>Pausado</b> por indicación del avance", "No incluido"],
        ["REQ-AUD-04 / 05", "Filtros FIR e IIR", "<b>Pausado</b> por indicación del avance", "No incluido"]]
S += table(rows, [0.95, 1.7, 2.45, 1.4])

# ---- c) despliegue
S += [H("c) Diagrama de despliegue (Documentación)."),
      P("El firmware <font name='MONO' size='9'>Pico2wAudioDSP_R1.uf2</font> corre íntegramente en la Pico 2 W. La CPU no participa en el muestreo: el ADC y el DMA lo hacen "
        "por hardware y la CPU solo consume lo acumulado. La laptop se usa únicamente como terminal y para graficar el espectro.")]
S += fig(os.path.join(HERE, "diagrams", "deployment.png"), 3.9, "Diagrama de despliegue.", maxh=6.4)

# ---- d) adquisicion
S += [H("d) Diseño del muestreo y la adquisición — REQ-AUD-02 (Implementación)."),
      SH("d.1 Elección de la frecuencia de muestreo"),
      P("Se eligió <b>Fs = 8 kHz</b> (Ts = 125 µs), por lo que la frecuencia de Nyquist es 4 kHz (Tan y Jiang, 2013, Sec. 2.1, pp. 15–21). El ejemplo de detección DTMF del libro usa la misma fs = 8 kHz (p. 383). El tono más alto es 1300 Hz y sus armónicos 2.º (2600 Hz) y 3.º (3900 Hz) "
        "quedan por debajo de Nyquist, de modo que no se pliegan; el 3.º queda a solo 100 Hz del límite, por lo que en fases con ruido de banda ancha convendrá un filtro "
        "antialiasing (su diseño práctico se trata en la Sec. 2.2.1, p. 25). El MAX4466 limita su propio ancho de banda (producto ganancia-ancho de banda de 600 kHz, es decir, unos 4.8 kHz con ganancia 125), pero "
        "<b>no es un filtro antialiasing diseñado</b>; es una limitación conocida. Además, 8 kHz reduce a la mitad la carga de cómputo respecto de 16 kHz."),
      SH("d.2 Muestreo disparado por hardware"),
      P("El ADC de la RP2350 opera con un reloj de 48 MHz y cada conversión dura 96 ciclos (2 µs). En modo de captura libre, el periodo de muestreo es "
        "(1 + clkdiv) ciclos de ese reloj, por lo que:")]
S += eq("clk", 0.40)
S += [P("El divisor se calcula en <font name='MONO' size='9'>audio_input_init()</font> como <font name='MONO' size='9'>48000000/Fs − 1</font>, que para 8 kHz es entero y exacto. "
        "Cada muestra se dispara por un contador de hardware, no por una interrupción ni por un temporizador de software, por lo que el periodo no depende de lo que haga la CPU "
        "(USB, impresión, cálculo). Tanto el reloj del ADC como la base de tiempo del sistema derivan del mismo cristal, de modo que la <i>fs</i> medida por software "
        "se compara contra una referencia coherente."),
      SH("d.3 Transferencia por DMA y buffer circular"),
      P("Un canal DMA con conteo ilimitado copia cada resultado del FIFO del ADC (solicitud <font name='MONO' size='9'>DREQ_ADC</font>, transferencias de 16 bits) a un buffer en RAM "
        "de 2048 muestras (4096 bytes) alineado a su tamaño. La dirección de escritura del DMA se configura con <i>ring</i> de 2<super>12</super> bytes, así que se envuelve "
        "sola y no se necesita ninguna interrupción para reiniciarla. El buffer retiene 256 ms de señal. La CPU lee con <font name='MONO' size='9'>audio_input_pull()</font>, "
        "que calcula el retraso a partir de la dirección de escritura del DMA; si al leer el retraso supera la mitad del buffer (1024 muestras = 128 ms) se incrementa el contador "
        "<i>overruns</i>, que debe permanecer en 0.")]
S += code("""
static uint16_t ring[2048] __attribute__((aligned(4096)));

adc_fifo_setup(true, true, 1, false, false);          /* FIFO + DREQ, 12 bits sin recortar */
adc_set_clkdiv(48000000.0f / (float)fs_hz - 1.0f);    /* 5999 -> 8 kHz */
channel_config_set_dreq(&c, DREQ_ADC);
channel_config_set_ring(&c, true, 12);                /* envuelve la direccion de escritura */
dma_channel_configure(dma_ch, &c, ring, &adc_hw->fifo,
                      dma_encode_endless_transfer_count(), true);
adc_run(true);
""")
S += [SH("d.4 Escalado y verificación"),
      P("Cada cuenta de 12 bits se normaliza a escala completa (el MAX4466 polariza su salida cerca de VCC/2, es decir, alrededor de 2048 cuentas):")]
S += eq("norm", 0.40)
S += [P("Una cuenta equivale a 3.3 V/4096 = 0.806 mV, o 1/2048 = 4.9×10<super>-4</super> de la escala completa. Cada segundo el firmware imprime la línea "
        "<font name='MONO' size='9'>[AUD]</font> con la frecuencia real de consumo (<i>fs</i>, muestras leídas entre el tiempo transcurrido), los <i>overruns</i>, la cola máxima "
        "del buffer, el periodo mínimo y máximo entre bloques, el nivel medio (DC), el valor pico a pico y el número de muestras recortadas. "
        "El criterio de aceptación es <i>fs</i> = 8000 Hz con <i>overruns</i> = 0; esta medición en la placa está pendiente (inciso i).")]
S += [P("<b>Cuantización.</b> Según Tan y Jiang (2013, Sec. 2.3, Ecs. 2.19–2.20, p. 38), un ADC de m bits tiene paso de cuantización Δ y potencia de ruido de cuantización Δ²/12 (Ec. 2.25, p. 42); "
        "para una senoide a escala completa la relación señal a ruido ideal es 1.76 + 6.02·m dB (Ec. 2.30, p. 43), es decir, 74.0 dB con m = 12. Es un valor teórico: el ADC real y el ruido del "
        "MAX4466 lo reducen, y no se ha medido.")]
S += eq("quant", 0.34); S += eq("snr", 0.34)

# ---- e) tonos
S += [H("e) Mapeo de tonos — REQ-AUD-01 (Implementación)."),
      P("La DFT de un bloque de N muestras entrega N coeficientes X(k) (Tan y Jiang, 2013, Ec. 4.18, p. 97); cada índice k es un <i>bin</i> centrado en la frecuencia (Ec. 4.21, p. 98):"),]
S += eq("dft", 0.38)
S += eq("bin", 0.40)
S += [P("Si el tono tiene frecuencia F tal que k = F·N/Fs es un entero, en el bloque caben exactamente k ciclos completos y toda la energía cae en un solo bin; si no es entero, "
        "la energía se reparte entre bins vecinos (fuga espectral). Con N = 320 y Fs = 8 kHz, la resolución en frecuencia es Δf = Fs/N (Ec. 4.26, p. 98):")]
S += eq("hz", 0.38)
rows = [["Campo", "F (Hz)", "k = F·N/Fs", "ω<sub>0</sub> = 2πk/N (rad)", "c = 2cos ω<sub>0</sub>", "Bin FFT 1024 (F/7.8125)"],
        ["1 (A)", "1000", "40", "0.785398 (π/4)", "1.414214", "128.0"],
        ["2 (B)", "1300", "52", "1.021018", "1.044997", "166.4"]]
S += table(rows, [0.7, 0.7, 0.95, 1.5, 1.2, 1.45], center_cols=(0, 1, 2, 3, 4, 5))
S += [P("<b>Cumplimiento de REQ-AUD-01.</b> La separación entre campos es 1300 − 1000 = <b>300 Hz</b> (requisito mínimo: 150 Hz), equivalente a 12 bins de Goertzel. "
        "Con la ventana Hanning el lóbulo principal de cada bin mide ±2 bins (±50 Hz, 100 Hz entre ceros), de modo que los lóbulos de los dos tonos no se traslapan; incluso el mínimo "
        "de 150 Hz (6 bins) quedaría separado. Ambos tonos superan los 100 Hz, lejos del ruido grave de motores. Ninguno es múltiplo del otro (1300/1000 no es entero), "
        "y el 2.º armónico de 1000 Hz (2000 Hz) no coincide con 1300 Hz. Al arrancar, <font name='MONO' size='9'>r1_tones_init()</font> verifica separación, frecuencia mínima y k entero, e imprime "
        "los coeficientes; la prueba en PC repite esa verificación.")]

# ---- f) goertzel
S += [H("f) Algoritmo de Goertzel — REQ-AUD-07 (Implementación)."),
      SH("f.1 Fundamento"),
      P("El algoritmo sigue la formulación de Tan y Jiang (2013, Sec. 8.11.3, pp. 377–383), que es la referencia del curso. Goertzel calcula el coeficiente X(k) de un solo bin con un filtro IIR de segundo orden "
        "cuya función de transferencia es (Ec. 8.68, p. 377):")]
S += eq("H", 0.34)
S += [P("El filtro se alimenta con los N datos x(0), …, x(N−1) y un dato adicional x(N) = 0, es decir, se procesa <b>N + 1 veces</b> (Ec. 8.70). Con la estructura de forma directa II (Fig. 8.53, p. 378) "
        "las ecuaciones de diferencias son (Ecs. 8.71–8.73):")]
S += eq("rec", 0.34); S += eq("yN", 0.32)
S += [P("Como solo interesa la magnitud, se evita la aritmética compleja: al multiplicar X(k) por su conjugado y usar W<sub>N</sub><super>k</super> + W<sub>N</sub><super>−k</super> = 2cos(2πk/N) "
        "(derivación en pp. 378–379) resulta la Ec. (8.74):")]
S += eq("mag", 0.34)
S += [P("Esta es exactamente la cuenta del Programa 8.20 del libro (<font name='MONO' size='9'>galg</font>, p. 382). La adaptamos a C en <font name='MONO' size='9'>goertzel_core()</font> "
        "(<font name='MONO' size='9'>src/tone_goertzel.c</font>) y a MATLAB en <font name='MONO' size='9'>matlab/galg.m</font>. El costo es <b>una multiplicación por iteración y por tono</b> "
        "(642 por bloque con dos tonos), contra N multiplicaciones complejas por bin de una DFT directa y (N/2)·log<sub>2</sub>N = 5120 de una FFT de 1024 puntos (p. 126). "
        "La fase se descarta, lo cual es suficiente para detectar tonos."),
      SH("f.2 Selección del bin, ventana y escala"),
      P("El libro aplica el detector DTMF con fs = 8 kHz y N = 205, y redondea el bin con k = round(f·N/fs) (Ec. 8.79 y Tabla 8.12, pp. 383–384; Ejemplo 8.29, pp. 384–385). Ese redondeo deja a cada tono "
        "fuera del centro de su bin. Aquí se eligió N = 320 precisamente para que k = F·N/Fs sea <b>entero</b> en ambos campos (inciso e), de modo que no haya error de bin. "
        "Los coeficientes calculados en el Ejemplo 8.29 (1.5623 y 1.1631) se reproducen en la prueba en PC con la misma fórmula."),
      P("Se aplica la ventana Hanning de la Ec. (4.32) del libro (p. 110), que se usa para reducir la fuga espectral (Sec. 4.3, pp. 107–110):")]
S += eq("hann", 0.34)
S += [P("La ventana Hanning reduce los lóbulos laterales a −31 dB (contra −13 dB de la rectangular), con una pérdida máxima por <i>scalloping</i> de 1.42 dB (Harris, 1978). "
        "El libro calcula el espectro de amplitud sin ventana como A<sub>k</sub> = 2|X(k)|/N (Ec. 8.78, p. 383). Con ventana, un seno de amplitud A en el bin da |X(k)| ≈ (A/2)·Σw[n], de modo que "
        "la amplitud pico se recupera dividiendo entre la suma de la ventana, que para la Ec. (4.32) es (N − 1)/2 = 159.5:")]
S += eq("amp", 0.34)
S += [P("Antes de la ventana se resta la <b>media del bloque</b> para quitar el offset del ADC (polarización del MAX4466); no es un filtro, solo un ajuste de nivel por bloque. "
        "La recursión se ejecuta en <b>doble precisión</b>: cerca de la resonancia el resonador acumula energía durante 321 iteraciones y el redondeo de <i>float</i> podría derivar. "
        "La ventana se precalcula en una tabla de 320 valores y el bloque (ya con la ventana aplicada) se guarda en un arreglo de 320 muestras.")]
S += code("""
/* Programa 8.20 (galg) de Tan y Jiang (2013), p. 382: N+1 iteraciones con x(N) = 0 */
static double goertzel_core(const float *x, int N, double c, double w0, double *re, double *im) {
    double v1 = 0.0, v2 = 0.0;                      /* v(n-1), v(n-2) */
    for (int n = 0; n <= N; n++) {
        double xn = (n < N) ? (double)x[n] : 0.0;   /* x(N) = 0 */
        double v0 = c * v1 - v2 + xn;               /* Ec. (8.71) */
        v2 = v1; v1 = v0;                           /* al salir: v1 = v(N), v2 = v(N-1) */
    }
    if (re) *re = v1 - cos(w0) * v2;                /* X(k) = v(N) - W_N^k v(N-1), Ecs. (8.72)-(8.73) */
    if (im) *im = sin(w0) * v2;
    double p = v1*v1 + v2*v2 - c*v1*v2;             /* |X(k)|^2, Ec. (8.74) */
    return p > 0.0 ? p : 0.0;
}

/* por bloque de N = 320: media -> ventana Hanning (Ec. 4.32) -> Goertzel por tono -> A = 2|X| / sum(w) */
for (int t = 0; t < R1_NTONES; t++) {
    double w0 = TWO_PI * (double)TONE_HZ[t] / DSP_FS_HZ;
    double p = goertzel_core(g->buf, R1_N, g_coef[t], w0, NULL, NULL);
    g->out.mag[t] = (float)(2.0 * sqrt(p) / g_wsum);
}
""")
S += [SH("f.3 Decisión de campo"),
      P("En este avance la decisión es por umbral, sin las validaciones de REQ-AUD-08. El libro decide con un umbral igual a la suma de los siete valores espectrales dividida entre 4 (Fig. 8.55, p. 384), "
        "adecuado cuando siempre hay exactamente dos tonos presentes (DTMF). Aquí el silencio es un estado válido, por lo que se calibra el umbral con el ruido ambiente: durante 40 bloques "
        "(1.6 s en silencio, comando <font name='MONO' size='9'>c</font>; función <font name='MONO' size='9'>r1_det_update()</font>, la misma que usa la simulación) se "
        "estiman con el método de Welford la media μ y la desviación σ de la amplitud de ruido en cada tono, y se fija")]
S += eq("thr", 0.34)
S += [P("El campo reportado es el tono de mayor amplitud si supera su umbral; en caso contrario es 0. Hasta calibrar, el umbral es 0.05. Un cambio de campo se muestra después de dos "
        "bloques consecutivos iguales (80 ms), solo para que la pantalla no parpadee; no es la validación de duración mínima.")]
rows = [["Tono", "A real", "A estimada", "Error", "Lectura del otro tono"],
        ["1000 Hz", "0.50", "0.5000", "0.01 %", "0.00001"], ["1300 Hz", "0.50", "0.5000", "0.00 %", "0.00003"],
        ["1000 Hz", "0.10", "0.1001", "0.11 %", "0.00000"], ["1300 Hz", "0.10", "0.1000", "0.00 %", "0.00000"],
        ["1000 Hz", "0.03", "0.0297", "0.87 %", "0.00000"], ["1300 Hz", "0.03", "0.0300", "0.01 %", "0.00002"]]
S += [P("<b>Resultados (PC, señal con offset de 0.02 y cuantizada a 12 bits).</b> El error máximo es 0.87 % en A = 0.03, comparable con el paso de cuantización "
        "(4.9×10<super>-4</super>, 1.6 % de esa amplitud). La fuga hacia el otro tono es de a lo sumo 3×10<super>-5</super>, es decir, −84 dB respecto de A = 0.5. "
        "Además, la implementación se verificó contra los ejemplos numéricos del propio libro (inciso i).")]
S += table(rows, [1.0, 0.9, 1.1, 0.9, 1.7], center_cols=(0, 1, 2, 3, 4))
S += fig(os.path.join(HERE, "..", "figs", "m10_goertzel.png"), 6.3,
         "Figura. Goertzel en MATLAB (<font name='MONO' size='8'>explain_goertzel.m</font>, que usa <font name='MONO' size='8'>galg.m</font>): resonador acumulando en resonancia (arriba izquierda), bins útiles cada 25 Hz (arriba derecha), "
         "fuga espectral con k entero y no entero (abajo izquierda) y respuesta de cada bin como filtro pasabanda (abajo derecha).")

# ---- g) fft
S += [H("g) Diagnóstico espectral con FFT — REQ-AUD-09 (Implementación)."),
      P("El diagnóstico espectral usa una FFT de <b>1024 puntos</b> (potencia de 2, 2<super>10</super>) escrita desde cero en <font name='MONO' size='9'>src/fft.c</font>, "
        "sin librerías, con resolución ΔF = 8000/1024 = <b>7.8125 Hz</b> y 513 bins útiles de 0 a 4000 Hz. No hay <i>zero-padding</i>: los 1024 puntos son muestras reales, "
        "de modo que la resolución es la verdadera (Ec. 4.26, p. 98). A diferencia del Goertzel (N = 320), aquí N se elige potencia de 2 porque el algoritmo radix-2 lo requiere."),
      SH("g.1 Algoritmo"),
      P("Es la FFT por decimación en el tiempo de Tan y Jiang (2013, Sec. 4.5.2, pp. 128–130), radix-2 e in situ. (1) Se resta la media y se aplica la ventana Hanning (Ec. 4.32). (2) Las muestras se reordenan en orden bit-reverso con una "
        "tabla de 1024 índices; el libro muestra el caso de 8 puntos, 0, 4, 2, 6, 1, 5, 3, 7 (Tabla 4.2 y Fig. 4.36, p. 126), que la prueba en PC reproduce con la misma función. (3) Se ejecutan 10 etapas de mariposas; en cada una se calcula (Ecs. 4.52 y 4.54, p. 129)")]
S += eq("fly", 0.38)
S += [P("con los twiddles W<sub>N</sub><super>m</super> precalculados en una tabla de 512 entradas (4096 bytes). El costo es (N/2)·log<sub>2</sub>N = 5120 mariposas, el mismo ejemplo que da el libro (p. 126), cada una con una "
        "multiplicación compleja y dos sumas complejas, en <i>float</i> de precisión simple (la Cortex-M33 tiene FPU de precisión simple). (4) La magnitud se convierte a "
        "dBFS con la misma escala de ventana que el Goertzel (cf. Ec. 4.19, p. 97), de modo que una senoide de amplitud 1.0 centrada en un bin da 0 dBFS:")]
S += eq("dbfs", 0.38)
S += code("""
for (int len = 2; len <= R1_FFT_N; len <<= 1) {          /* 10 etapas */
    int half = len >> 1, step = R1_FFT_N / len;
    for (int i = 0; i < R1_FFT_N; i += len)
        for (int k = 0; k < half; k++) {
            float wr = tw_re[k * step], wi = tw_im[k * step];   /* W_N^(k*step) */
            int a = i + k, b = a + half;
            float vr = re[b]*wr - im[b]*wi, vi = re[b]*wi + im[b]*wr;
            re[b] = re[a] - vr;  im[b] = im[a] - vi;            /* b' = a - W b */
            re[a] += vr;         im[a] += vi;                   /* a' = a + W b */
        }
}
""")
S += [SH("g.2 Visualización"),
      P("La Pico conserva las últimas 1024 muestras en un historial circular (128 ms de señal). Con el comando <font name='MONO' size='9'>s</font> envía un espectro y con "
        "<font name='MONO' size='9'>m</font> uno cada 250 ms, en una línea de texto "
        "<font name='MONO' size='9'>SPEC,Fs,N,µs,v0,…,v512</font> con valores en décimas de dBFS (mínimo −140.0) y el tiempo que tardó la FFT. El programa "
        "<font name='MONO' size='9'>host/spectrum_viewer.py</font> lee el puerto serie y grafica el espectro con los dos campos marcados, el pico máximo y el estado. "
        "Lee Fs y los tonos de <font name='MONO' size='9'>dsp_config.h</font>, por lo que no se desincroniza del firmware."),
      SH("g.3 Resultados (PC)")]
rows = [["Tono", "A", "Esperado", "Pico FFT", "Bin", "Amplitud medida"],
        ["1000 Hz", "0.3", "−10.46 dBFS", "1000.0 Hz", "128", "−10.46 dBFS"],
        ["1300 Hz", "0.3", "−10.46 dBFS", "1296.9 Hz", "166", "−11.36 dBFS"]]
S += table(rows, [0.9, 0.5, 1.2, 1.1, 0.6, 1.5], center_cols=(0, 1, 2, 3, 4, 5))
S += [P("El pico de 1300 Hz queda 0.90 dB por debajo del de 1000 Hz aunque ambos tengan la misma amplitud. No es un error: 1300 Hz cae en el bin 166.4, a δ = 0.4 bins del centro, y la "
        "ventana Hanning atenúa ese desplazamiento según")]
S += eq("scal", 0.36)
S += [P("lo que concuerda con la medición (−0.90 dB frente a −0.91 dB analítico). El 1000 Hz, en cambio, cae exactamente en el bin 128. Además, se comparó la FFT contra una DFT directa de doble precisión en "
        "bins distribuidos del espectro (los que superan −80 dBFS): el error máximo fue 0.0000 dB, con tolerancia de 0.05 dB.")]
S += fig(os.path.join(HERE, "..", "figs", "espectro_demo.png"), 5.6,
         "Figura. Visor <font name='MONO' size='8'>spectrum_viewer.py</font> con señal <b>sintética</b> (modo <font name='MONO' size='8'>--demo</font>): "
         "tono de 1000 Hz, ruido de fondo y una componente de 60 Hz. Con la placa conectada se grafica el espectro real del micrófono.")

# ---- h) actividad
S += [H("h) Diagrama de actividad (Documentación)."),
      P("El bucle principal de <font name='MONO' size='9'>src/main.c</font> atiende, en cada vuelta, los comandos del teclado, las muestras acumuladas por el DMA y las tareas periódicas "
        "(estado cada segundo y espectro bajo demanda). Como el muestreo es por hardware, el tiempo que tarde una vuelta no afecta a Fs mientras el buffer de 256 ms no se llene.")]
S += fig(os.path.join(HERE, "diagrams", "activity.png"), 5.4, "Diagrama de actividad del procesamiento por bloque.", maxh=7.0)

# ---- i) verificacion
S += [H("i) Resultados de verificación y validación en la placa (Documentación)."),
      P("<b>Pruebas en PC</b> (<font name='MONO' size='9'>host/r1_test.c</font>, ejecutable con <font name='MONO' size='9'>make test</font>). Compilan la misma fuente de <font name='MONO' size='9'>src/</font> que corre en la Pico "
        "y alimentan señales sintéticas cuantizadas a 12 bits con offset de ADC. Todas las pruebas pasan; el registro completo está en <font name='MONO' size='9'>docs/r1_test_log.txt</font>.")]
rows = [["Prueba", "Criterio", "Resultado"],
        ["Separación y k entero (REQ-AUD-01)", "≥ 150 Hz; k entero; > 100 Hz", "300 Hz; k = 40 y 52"],
        ["Amplitud del Goertzel (REQ-AUD-07)", "error < 2 %", "máx. 0.87 %"],
        ["Fuga hacia el otro tono", "< 1 % de A + 0.002", "≤ 3×10<super>-5</super>"],
        ["Mapeo silencio / A / B", "campo 0 / 1 / 2", "0 / 1 / 2"],
        ["Tono intermedio (1150 Hz, A = 0.2)", "ambos campos < 0.02", "0.00002 y 0.00002"],
        ["A = 0.2 y B = 0.1 simultáneos", "mide cada uno", "0.2000 y 0.1000"],
        ["Pico de la FFT (REQ-AUD-09)", "dentro de ±½ bin; amplitud ±1.5 dB", "1000.0 Hz y 1296.9 Hz; −10.46 y −11.36 dBFS"],
        ["FFT contra DFT directa", "error < 0.05 dB", "0.0000 dB"],
        ["Goertzel contra DFT directa (N = 320, k = 40)", "error < 10<super>-9</super>", "8×10<super>-14</super>"],
        ["Bloque completo (media + Hanning + Goertzel) contra DFT directa", "error relativo < 10<super>-5</super>", "4×10<super>-8</super>"],
        ["Ejemplo 8.26 del libro (x = [1 2 3 4], k = 1)", "X(1) = −2 + j2; |X|² = 8; A = 0.7071", "−2.0000 + j2.0000; 8; 0.7071"],
        ["Ejemplo 8.27 del libro (k = 0)", "X(0) = 10; |X|² = 100; A = 2.5", "10.0000; 100; 2.5000"],
        ["Ejemplo 8.29 del libro (N = 205)", "2cos(2π·22/205) = 1.5623; 2cos(2π·31/205) = 1.1631", "1.5623; 1.1631"],
        ["Tabla 4.2 del libro (bit-reverso de 8 puntos)", "0 4 2 6 1 5 3 7", "0 4 2 6 1 5 3 7"]]
S += table(rows, [2.4, 2.0, 2.1])
S += [SH("i.1 Simulación del canal del micrófono"),
      P("Para estimar el comportamiento de la cadena completa antes de medir en la placa, <font name='MONO' size='9'>host/r1_sim.c</font> genera la señal que vería el ADC con un <b>modelo supuesto</b> "
        "del MAX4466 y la procesa con las funciones reales del firmware (<font name='MONO' size='9'>r1_goertzel_push()</font> y <font name='MONO' size='9'>r1_det_update()</font>). "
        "Supuestos (escala completa = 1.0 = 1.65 V): error de polarización de +0.03 (≈ +50 mV), ruido de banda ancha de 0.010 rms (16.5 mV), zumbido de 60 Hz de 0.003 y cuantización de 12 bits. "
        "Estos valores <b>no fueron medidos</b>; deben sustituirse por los reales cuando se mida el micrófono. Registro: <font name='MONO' size='9'>docs/r1_sim_log.txt</font>.")]
rows = [["Concepto", "Resultado simulado"],
        ["Nivel medio / pico a pico tras la cuantización", "2109 cuentas (≈ 2048 + 0.03·2048) / 152 cuentas; sin recorte"],
        ["Amplitud de ruido en los bins de Goertzel", "0.0012 (media) en ambos campos"],
        ["Umbrales calibrados (1.6 s en silencio)", "0.0100 en ambos campos (los fija el piso de 0.01 = −40 dBFS, no el ruido)"],
        ["Falsas alarmas en 10 min de silencio", "0"],
        ["Tono mínimo detectado (≥ 98 % de 200 pruebas)", "A = 0.010 (16.5 mV, −40 dBFS) en ambos campos; con A = 0.008 solo 0.5 % y 1.5 %"],
        ["Detección equivocada de campo", "0 en todas las pruebas"],
        ["Latencia de detección", "65–90 ms con A ≥ 0.012; ≈ 230 ms en el límite (A = 0.010)"]]
S += table(rows, [2.6, 3.9])
S += [P("<b>Interpretación.</b> La sensibilidad mínima la determina el piso del umbral (0.01), no el ruido: la amplitud de ruido en el bin es unas 8 veces menor. El piso es conservador y podría bajarse "
        "en una fase posterior si la medición real lo permite. La latencia de 65–90 ms corresponde a un bloque de 40 ms parcialmente cubierto más el segundo bloque exigido para mostrar el cambio de campo. "
        "Como el modelo es supuesto, estas cifras sirven para dimensionar la prueba física, no para sustituirla."),
      SH("i.2 Validación pendiente en la placa"),
      P("No se ha ejecutado aún el firmware con el micrófono conectado. Las mediciones siguientes se registrarán con los valores reales cuando se realicen:")]
rows = [["Medición en la Pico 2 W + MAX4466", "Criterio de aceptación", "Valor medido"],
        ["Frecuencia de muestreo real (línea [AUD])", "fs = 8000.0 Hz y overruns = 0 durante varios minutos", "—"],
        ["Nivel DC y rango", "DC ≈ 2048 cuentas; sin recorte (clip = 0) con tono fuerte", "—"],
        ["Detección de tonos limpios", "1000 Hz → campo 1; 1300 Hz → campo 2; silencio → 0", "—"],
        ["Umbral calibrado (comando c)", "sin falsos disparos en silencio", "—"],
        ["Pico de la FFT con el visor", "coincide con cada línea de campo (±8 Hz)", "—"],
        ["Tiempo de cómputo de la FFT (campo µs de SPEC)", "registrar el valor medido", "—"]]
S += table(rows, [2.5, 3.0, 1.0], center_cols=(2,))

# ---- problemas
S += [PageBreak(), P("<b>Describe los problemas encontrados y cómo se resolvieron.</b>", bodyL),
      P("<b>1. El pin GP29 no es utilizable.</b> El micrófono se había asignado a GP29, pero en la Pico 2 W ese pin no sale al conector: es ADC3 conectado al divisor de VSYS y comparte línea "
        "con el reloj del chip WiFi. Se movió la entrada a GP26 (ADC0), que sí está disponible en el conector; la asignación es un parámetro de compilación."),
      P("<b>2. Pruebas desactualizadas al cambiar los tonos.</b> Al cambiar la configuración de tonos de 700/1000 Hz a 1000/1300 Hz con N = 320, una prueba seguía usando 850 Hz como "
        "tono «entre A y B» y etiquetas fijas; con los nuevos tonos 850 Hz ya no estaba entre ellos. Se detectó revisando el registro y se reescribió la prueba con el punto medio calculado "
        "(1150 Hz) y etiquetas genéricas, para que siga correcta ante cualquier cambio de tonos."),
      P("<b>3. Diferencia aparente de amplitud entre tonos en la FFT.</b> El pico de 1300 Hz salía 0.9 dB más bajo que el de 1000 Hz con la misma amplitud. No era un error de escala: "
        "1300 Hz cae entre bins (166.4) y la ventana Hanning produce esa pérdida; se comprobó analíticamente (−0.91 dB). El Goertzel no tiene este efecto porque k = 52 es entero con N = 320, así que las amplitudes de los dos campos son comparables entre sí."),
      P("<b>Limitación abierta.</b> La validación en la placa con el micrófono real sigue pendiente (inciso i); hasta entonces el muestreo determinista está justificado por diseño "
        "pero no medido.")]

# ---- bibliografia
bib = [
 "Cooley, J. W., &amp; Tukey, J. W. (1965). An algorithm for the machine calculation of complex Fourier series. <i>Mathematics of Computation, 19</i>(90), 297–301.",
 "Goertzel, G. (1958). An algorithm for the evaluation of finite trigonometric series. <i>The American Mathematical Monthly, 65</i>(1), 34–35.",
 "Harris, F. J. (1978). On the use of windows for harmonic analysis with the discrete Fourier transform. <i>Proceedings of the IEEE, 66</i>(1), 51–83.",
 "Maxim Integrated. (s.f.). <i>MAX4465–MAX4469: Microphone preamplifiers</i> [Hoja de datos].",
 "Oppenheim, A. V., &amp; Schafer, R. W. (2010). <i>Discrete-time signal processing</i> (3.ª ed.). Pearson.",
 "Raspberry Pi Ltd. (s.f.-a). <i>Pico 2 W datasheet</i>. https://datasheets.raspberrypi.com/picow/pico-2-w-datasheet.pdf",
 "Raspberry Pi Ltd. (s.f.-b). <i>RP2350 datasheet</i>. https://datasheets.raspberrypi.com/rp2350/rp2350-datasheet.pdf",
 "Raspberry Pi Ltd. (s.f.-c). <i>Raspberry Pi Pico-series C/C++ SDK</i>. https://datasheets.raspberrypi.com/pico/raspberry-pi-pico-c-sdk.pdf",
 "Tan, L., &amp; Jiang, J. (2013). <i>Digital signal processing: Fundamentals and applications</i> (2.ª ed.). Academic Press.",
]
bibS = ParagraphStyle("bib", parent=bodyL, leftIndent=24, firstLineIndent=-24, fontSize=10.5, leading=14)
S += [Spacer(1, 6), P("<b>Bibliografía</b>", bodyL)] + [P(b, bibS) for b in bib]

doc.build(S)
print("PDF:", os.path.abspath(OUT))
