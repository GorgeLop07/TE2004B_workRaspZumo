# -*- coding: utf-8 -*-
"""Genera docs/Reporte_Revision1_DSP.pdf (formato del 'Avance de Reto: Entrega 2')."""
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
OUT = os.path.join(HERE, "..", "Reporte_Revision1_DSP.pdf")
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
                      title="Avance de Reto: Módulo DSP — Revisión 1", author="TE2004B Grupo 601")
doc.addPageTemplates([PageTemplate(id="p", frames=[Frame(doc.leftMargin, doc.bottomMargin, doc.width, doc.height, id="f")], onPage=on_page)])
S = []

# ---- portada
logo = Image(os.path.join(HERE, "assets", "logo_tec.png"), 2.3 * inch, 2.3 * inch); logo.hAlign = "CENTER"
S += [Spacer(1, 20), P("<b>Instituto Tecnológico y de Estudios Superiores de Monterrey<br/>Campus Mty</b>", cov), Spacer(1, 24), logo, Spacer(1, 26),
      P("<b><u>Diseño de sistemas embebidos avanzados</u></b>", cov), Spacer(1, 10), P(f"<b>{CODE_TITLE}</b>", cov),
      P("Módulo DSP de audio — Revisión 1", cov), Spacer(1, 18)]
for m in TEAM: S.append(P(m, cov))
S += [Spacer(1, 30), P("TE2004B - Profesor Alfonso Ávila", cov), Spacer(1, 8), P("<b>Grupo 601</b>", cov), Spacer(1, 70), P(DATE, cov), PageBreak()]

# ---- encabezado
S += [P(CODE_TITLE, titl), P("Diseño de sistemas embebidos avanzados", tsub), P("Tecnológico de Monterrey, Departamento de Ingeniería y Ciencias", tsub2)]
S += [P("Este reporte documenta la <b>Revisión 1</b> del módulo DSP de audio y acompaña al proyecto <font name='MONO' size='9'>Pico2wAudioDSP_R1</font> "
        "que se carga en la Raspberry Pi Pico 2 W. El alcance es la infraestructura base: estructura del proyecto, adquisición determinista, mapeo de tonos, "
        "algoritmo de Goertzel y diagnóstico por FFT. Por indicación de la revisión, <b>no incluye</b> inyección de ruido (REQ-AUD-03) ni filtros FIR/IIR "
        "(REQ-AUD-04 y REQ-AUD-05). Los resultados presentados provienen de pruebas en PC y de una <b>simulación del canal del micrófono</b> que ejecutan el mismo código fuente que corre en la Pico; "
        "<b>no se han realizado aún mediciones físicas con el MAX4466</b> en la placa, y su validación se lista en el inciso i).")]

# ---- a) contexto
S += [H("a) Diagrama de contexto actualizado (Documentación)."),
      P("El módulo recibe sonido ambiente a través del micrófono MAX4466, lo digitaliza y calcula la energía en dos tonos de comando y el espectro completo. "
        "El operador lo supervisa por USB. El enlace CAN hacia el Zumo 2040 (ID 0x102) queda fuera de esta revisión y se muestra punteado.")]
S += fig(os.path.join(HERE, "diagrams", "context.png"), 6.5, "Diagrama de contexto del módulo DSP en la Revisión 1.")

# ---- b) requerimientos
S += [H("b) Tabla de requerimientos actualizada (Documentación).")]
rows = [["ID", "Requerimiento", "Implementación", "Evidencia"],
        ["REQ-AUD-02", "Lectura determinista de la señal del micrófono", "ADC con reloj dividido por hardware (Fs = 8 kHz) y DMA a buffer circular de 2048 muestras", "Inciso d); <font name='MONO' size='8'>audio_input.c</font>; línea [AUD]"],
        ["REQ-AUD-01", "Tonos de comando separados al menos 150 Hz", "Campo 1 = 1000 Hz, campo 2 = 1300 Hz; separación 300 Hz; k = 40 y 52 (enteros)", "Inciso e); prueba en PC"],
        ["REQ-AUD-07", "Energía espectral con Goertzel", "Goertzel por bloque de N = 320 (40 ms), ventana Hann, recursión en doble precisión", "Inciso f); prueba en PC"],
        ["REQ-AUD-09", "Diagnóstico espectral (FFT)", "FFT radix-2 propia de 1024 puntos, Hann, salida en dBFS y visor en PC", "Inciso g); prueba en PC"],
        ["REQ-AUD-03", "Ruido AWGN y NoiseX-92", "<b>Pausado</b> por indicación de la revisión", "No incluido"],
        ["REQ-AUD-04 / 05", "Filtros FIR e IIR", "<b>Pausado</b> por indicación de la revisión", "No incluido"]]
S += table(rows, [0.95, 1.7, 2.45, 1.4])

# ---- c) despliegue
S += [H("c) Diagrama de despliegue (Documentación)."),
      P("El firmware <font name='MONO' size='9'>Pico2wAudioDSP_R1.uf2</font> corre íntegramente en la Pico 2 W. La CPU no participa en el muestreo: el ADC y el DMA lo hacen "
        "por hardware y la CPU solo consume lo acumulado. La laptop se usa únicamente como terminal y para graficar el espectro.")]
S += fig(os.path.join(HERE, "diagrams", "deployment.png"), 3.9, "Diagrama de despliegue.", maxh=6.4)

# ---- d) adquisicion
S += [H("d) Diseño del muestreo y la adquisición — REQ-AUD-02 (Implementación)."),
      SH("d.1 Elección de la frecuencia de muestreo"),
      P("Se eligió <b>Fs = 8 kHz</b> (Ts = 125 µs), por lo que la frecuencia de Nyquist es 4 kHz. El tono más alto es 1300 Hz y sus armónicos 2.º (2600 Hz) y 3.º (3900 Hz) "
        "quedan por debajo de Nyquist, de modo que no se pliegan; el 3.º queda a solo 100 Hz del límite, por lo que en fases con ruido de banda ancha convendrá un filtro "
        "antialiasing. El MAX4466 limita su propio ancho de banda (producto ganancia-ancho de banda de 600 kHz, es decir, unos 4.8 kHz con ganancia 125), pero "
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

# ---- e) tonos
S += [H("e) Mapeo de tonos — REQ-AUD-01 (Implementación)."),
      P("La DFT de un bloque de N muestras entrega N coeficientes X(k); cada índice k es un <i>bin</i> centrado en la frecuencia"),]
S += eq("dft", 0.38)
S += eq("bin", 0.40)
S += [P("Si el tono tiene frecuencia F tal que k = F·N/Fs es un entero, en el bloque caben exactamente k ciclos completos y toda la energía cae en un solo bin; si no es entero, "
        "la energía se reparte entre bins vecinos (fuga espectral). Con N = 320 y Fs = 8 kHz:")]
S += eq("hz", 0.38)
rows = [["Campo", "F (Hz)", "k = F·N/Fs", "ω<sub>0</sub> = 2πk/N (rad)", "c = 2cos ω<sub>0</sub>", "Bin FFT 1024 (F/7.8125)"],
        ["1 (A)", "1000", "40", "0.785398 (π/4)", "1.414214", "128.0"],
        ["2 (B)", "1300", "52", "1.021018", "1.044997", "166.4"]]
S += table(rows, [0.7, 0.7, 0.95, 1.5, 1.2, 1.45], center_cols=(0, 1, 2, 3, 4, 5))
S += [P("<b>Cumplimiento de REQ-AUD-01.</b> La separación entre campos es 1300 − 1000 = <b>300 Hz</b> (requisito mínimo: 150 Hz), equivalente a 12 bins de Goertzel. "
        "Con ventana Hann el lóbulo principal de cada bin mide ±2 bins (±50 Hz, 100 Hz entre ceros), de modo que los lóbulos de los dos tonos no se traslapan; incluso el mínimo "
        "de 150 Hz (6 bins) quedaría separado. Ambos tonos superan los 100 Hz, lejos del ruido grave de motores. Ninguno es múltiplo del otro (1300/1000 no es entero), "
        "y el 2.º armónico de 1000 Hz (2000 Hz) no coincide con 1300 Hz. Al arrancar, <font name='MONO' size='9'>r1_tones_init()</font> verifica separación, frecuencia mínima y k entero, e imprime "
        "los coeficientes; la prueba en PC repite esa verificación.")]

# ---- f) goertzel
S += [H("f) Algoritmo de Goertzel — REQ-AUD-07 (Implementación)."),
      SH("f.1 Fundamento"),
      P("Goertzel obtiene un solo coeficiente X(k) sin calcular los demás. Se parte de que X(k) es la salida, tras N muestras, del filtro complejo de primer orden "
        "1/(1 − e<super>jω0</super>z<super>-1</super>), porque e<super>jω0N</super> = e<super>j2πk</super> = 1. Multiplicando numerador y denominador por (1 − e<super>-jω0</super>z<super>-1</super>) "
        "el filtro se implementa con un denominador de coeficientes <b>reales</b>:")]
S += eq("H", 0.38)
S += [P("Con ω0 = 2πk/N y c = 2cos ω0, la parte recursiva (que se ejecuta por cada muestra) es")]
S += eq("w0", 0.38); S += eq("rec", 0.38)
S += [P("y la parte no recursiva se evalúa una sola vez al final del bloque: X(k) = s[N−1] − e<super>-jω0</super>s[N−2]. Como solo se necesita la magnitud, se elimina la aritmética compleja:")]
S += eq("yN", 0.38); S += eq("mag", 0.38)
S += [P("Esto cuesta <b>una multiplicación por muestra y por tono</b> (640 por bloque con dos tonos), contra 320 multiplicaciones complejas por bin de una DFT directa y "
        "(N/2)·log<sub>2</sub>N = 5120 mariposas de una FFT de 1024 puntos. La fase se descarta, lo cual es suficiente para detectar tonos."),
      SH("f.2 Ventana, escala y preacondicionamiento"),
      P("Se aplica ventana Hann al bloque. Reduce los lóbulos laterales a −31 dB (contra −13 dB de la ventana rectangular) y decaen 18 dB por octava, con una pérdida máxima por "
        "<i>scalloping</i> de 1.42 dB (Harris, 1978). Con esa ventana, un seno de amplitud A en el bin da |X(k)| = A·N/4, por lo que la amplitud pico se recupera con:")]
S += eq("hann", 0.38); S += eq("amp", 0.38)
S += [P("Antes de la ventana se resta la <b>media del bloque</b> para quitar el offset del ADC (polarización del MAX4466); no es un filtro, solo un ajuste de nivel por bloque. "
        "La recursión se ejecuta en <b>doble precisión</b>: cerca de la resonancia el resonador acumula energía durante 320 iteraciones y el redondeo de <i>float</i> podría derivar. "
        "La Hann se precalcula en una tabla de 320 valores y el bloque se guarda en un arreglo de 320 muestras (1280 bytes cada uno).")]
S += code("""
bool r1_goertzel_push(r1_goertzel_t *g, float x) {
    g->buf[g->n++] = x;
    if (g->n < R1_N) return false;           /* bloque incompleto */
    g->n = 0;
    double sum = 0.0;                         /* 1) media del bloque (offset del ADC) */
    for (int i = 0; i < R1_N; i++) sum += g->buf[i];
    float mean = (float)(sum / R1_N);

    double s1[R1_NTONES] = {0}, s2[R1_NTONES] = {0};
    for (int i = 0; i < R1_N; i++) {          /* 2) Hann + recursion de Goertzel */
        double xw = (double)(g->buf[i] - mean) * g_hann[i];
        for (int t = 0; t < R1_NTONES; t++) {
            double s0 = xw + g_coef[t] * s1[t] - s2[t];   /* s[n] = x + c s[n-1] - s[n-2] */
            s2[t] = s1[t];  s1[t] = s0;
        }
    }
    for (int t = 0; t < R1_NTONES; t++) {     /* 3) |X|^2 y escala A = 4|X|/N */
        double p = s1[t]*s1[t] + s2[t]*s2[t] - g_coef[t]*s1[t]*s2[t];
        g->out.mag[t] = (float)(4.0 * sqrt(p > 0 ? p : 0) / R1_N);
    }
    return true;
}
""")
S += [SH("f.3 Decisión de campo"),
      P("En esta revisión la decisión es por umbral, sin las validaciones de REQ-AUD-08. Durante la calibración (40 bloques = 1.6 s en silencio, comando <font name='MONO' size='9'>c</font>; función <font name='MONO' size='9'>r1_det_update()</font>, la misma que usa la simulación) se "
        "estiman con el método de Welford la media μ y la desviación σ de la amplitud de ruido en cada tono, y se fija")]
S += eq("thr", 0.38)
S += [P("El campo reportado es el tono de mayor amplitud si supera su umbral; en caso contrario es 0. Hasta calibrar, el umbral es 0.05. Un cambio de campo se muestra después de dos "
        "bloques consecutivos iguales (80 ms), solo para que la pantalla no parpadee; no es la validación de duración mínima.")]
rows = [["Tono", "A real", "A estimada", "Error", "Lectura del otro tono"],
        ["1000 Hz", "0.50", "0.5000", "0.01 %", "0.00000"], ["1300 Hz", "0.50", "0.5000", "0.00 %", "0.00002"],
        ["1000 Hz", "0.10", "0.1001", "0.11 %", "0.00000"], ["1300 Hz", "0.10", "0.1000", "0.00 %", "0.00000"],
        ["1000 Hz", "0.03", "0.0297", "0.87 %", "0.00000"], ["1300 Hz", "0.03", "0.0300", "0.01 %", "0.00002"]]
S += [P("<b>Resultados (PC, señal con offset de 0.02 y cuantizada a 12 bits).</b> El error máximo es 0.87 % en A = 0.03, comparable con el paso de cuantización "
        "(4.9×10<super>-4</super>, 1.6 % de esa amplitud). La fuga hacia el otro tono es de a lo sumo 2×10<super>-5</super>, es decir, −88 dB respecto de A = 0.5.")]
S += table(rows, [1.0, 0.9, 1.1, 0.9, 1.7], center_cols=(0, 1, 2, 3, 4))
S += fig(os.path.join(HERE, "..", "figs", "m10_goertzel.png"), 6.3,
         "Figura. Goertzel en MATLAB (<font name='MONO' size='8'>explain_goertzel.m</font>): resonador acumulando en resonancia (arriba izquierda), bins útiles cada 25 Hz (arriba derecha), "
         "fuga espectral con k entero y no entero (abajo izquierda) y respuesta de cada bin como filtro pasabanda (abajo derecha).")

# ---- g) fft
S += [H("g) Diagnóstico espectral con FFT — REQ-AUD-09 (Implementación)."),
      P("El diagnóstico espectral usa una FFT de <b>1024 puntos</b> (potencia de 2, 2<super>10</super>) escrita desde cero en <font name='MONO' size='9'>src/fft.c</font>, "
        "sin librerías, con resolución ΔF = 8000/1024 = <b>7.8125 Hz</b> y 513 bins útiles de 0 a 4000 Hz. No hay <i>zero-padding</i>: los 1024 puntos son muestras reales, "
        "de modo que la resolución es la verdadera. A diferencia del Goertzel (N = 320), aquí N se elige potencia de 2 porque el algoritmo radix-2 lo requiere."),
      SH("g.1 Algoritmo"),
      P("Es una FFT de decimación en el tiempo, radix-2, in situ. (1) Se resta la media y se aplica la ventana Hann. (2) Las muestras se reordenan en orden bit-reverso con una "
        "tabla de 1024 índices. (3) Se ejecutan 10 etapas de mariposas; en cada una, para pares separados por len/2, se calcula")]
S += eq("fly", 0.38)
S += [P("con los twiddles W<sub>N</sub><super>m</super> precalculados en una tabla de 512 entradas (4096 bytes). El costo es (N/2)·log<sub>2</sub>N = 5120 mariposas, cada una con una "
        "multiplicación compleja y dos sumas complejas, en <i>float</i> de precisión simple (la Cortex-M33 tiene FPU de precisión simple). (4) La magnitud se convierte a "
        "dBFS con la misma escala de ventana que el Goertzel, de modo que una senoide de amplitud 1.0 centrada en un bin da 0 dBFS:")]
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
        ["1300 Hz", "0.3", "−10.46 dBFS", "1296.9 Hz", "166", "−11.37 dBFS"]]
S += table(rows, [0.9, 0.5, 1.2, 1.1, 0.6, 1.5], center_cols=(0, 1, 2, 3, 4, 5))
S += [P("El pico de 1300 Hz queda 0.91 dB por debajo del de 1000 Hz aunque ambos tengan la misma amplitud. No es un error: 1300 Hz cae en el bin 166.4, a δ = 0.4 bins del centro, y la "
        "ventana Hann atenúa ese desplazamiento según")]
S += eq("scal", 0.36)
S += [P("lo que concuerda con la medición (−0.91 dB). El 1000 Hz, en cambio, cae exactamente en el bin 128. Además, se comparó la FFT contra una DFT directa de doble precisión en "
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
        ["Fuga hacia el otro tono", "< 1 % de A + 0.002", "≤ 2×10<super>-5</super>"],
        ["Mapeo silencio / A / B", "campo 0 / 1 / 2", "0 / 1 / 2"],
        ["Tono intermedio (1150 Hz, A = 0.2)", "ambos campos < 0.02", "0.00001 y 0.00001"],
        ["A = 0.2 y B = 0.1 simultáneos", "mide cada uno", "0.2000 y 0.1000"],
        ["Pico de la FFT (REQ-AUD-09)", "dentro de ±½ bin; amplitud ±1.5 dB", "1000.0 Hz y 1296.9 Hz; −10.46 y −11.37 dBFS"],
        ["FFT contra DFT directa", "error < 0.05 dB", "0.0000 dB"]]
S += table(rows, [2.4, 2.0, 2.1])
S += [P("<b>Recursos del firmware</b> (compilación <font name='MONO' size='9'>-O2</font>, Pico SDK 2.3.1, placa <font name='MONO' size='9'>pico2_w</font>, sin avisos): 38 712 bytes de código y constantes en flash y "
        "36 728 bytes de RAM estática (incluye la pila USB). En RAM, la FFT usa 8 KB para las partes real e imaginaria, 4 KB de twiddles, 4 KB de ventana y 2 KB de tabla bit-reverso."),
      SH("i.1 Simulación del canal del micrófono (<u>no es una medición física</u>)"),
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

# ---- j) codigo
S += [H("j) Proyecto entregado y cómo cargarlo (Documentación)."),
      P("El proyecto está en la carpeta <font name='MONO' size='9'>Pico2wAudioDSP_R1</font>, independiente del proyecto completo del módulo DSP, y contiene solo lo de esta revisión.")]
S += code("""
Pico2wAudioDSP_R1/
  CMakeLists.txt, pico_sdk_import.cmake
  src/       main.c  audio_input.{c,h}  tone_goertzel.{c,h}  fft.{c,h}  dsp_config.h
  host/      r1_test.c (prueba en PC)  r1_sim.c (simulacion)  spectrum_viewer.py  Makefile
  matlab/    explain_goertzel.m  dsp_params.m
  firmware/  Pico2wAudioDSP_R1.uf2
  docs/      este reporte, r1_test_log.txt, r1_sim_log.txt, figs/
""", "Estructura")
S += [P("<b>Cargar en la Pico 2 W.</b> Conectar el micrófono (OUT a GP26, VCC a 3V3(OUT), GND a GND), mantener BOOTSEL al conectar el USB y copiar <font name='MONO' size='9'>firmware/Pico2wAudioDSP_R1.uf2</font> a la unidad "
        "<font name='MONO' size='9'>RP2350</font>. Para compilar desde el código: <font name='MONO' size='9'>mkdir build &amp;&amp; cd build &amp;&amp; cmake -G Ninja .. &amp;&amp; ninja</font>. "
        "El monitor serial (115200) acepta <font name='MONO' size='9'>h</font> ayuda, <font name='MONO' size='9'>k</font> tabla de tonos, <font name='MONO' size='9'>c</font> calibrar, "
        "<font name='MONO' size='9'>v</font> bloques, <font name='MONO' size='9'>s</font> un espectro y <font name='MONO' size='9'>m</font> espectro continuo. El pin del micrófono es GP26 y se puede cambiar con "
        "<font name='MONO' size='9'>-DMIC_GPIO=27</font> (o 28).")]

# ---- problemas
S += [PageBreak(), P("<b>Describe los problemas encontrados y cómo se resolvieron.</b>", bodyL),
      P("<b>1. El pin GP29 no es utilizable.</b> El micrófono se había asignado a GP29, pero en la Pico 2 W ese pin no sale al conector: es ADC3 conectado al divisor de VSYS y comparte línea "
        "con el reloj del chip WiFi. Se movió la entrada a GP26 (ADC0), que sí está disponible en el conector; la asignación es un parámetro de compilación."),
      P("<b>2. Pruebas desactualizadas al cambiar los tonos.</b> Al cambiar la configuración de tonos de 700/1000 Hz a 1000/1300 Hz con N = 320, una prueba seguía usando 850 Hz como "
        "tono «entre A y B» y etiquetas fijas; con los nuevos tonos 850 Hz ya no estaba entre ellos. Se detectó revisando el registro y se reescribió la prueba con el punto medio calculado "
        "(1150 Hz) y etiquetas genéricas, para que siga correcta ante cualquier cambio de tonos."),
      P("<b>3. Diferencia aparente de amplitud entre tonos en la FFT.</b> El pico de 1300 Hz salía 0.9 dB más bajo que el de 1000 Hz con la misma amplitud. No era un error de escala: "
        "1300 Hz cae entre bins (166.4) y la ventana Hann produce esa pérdida; se comprobó analíticamente (−0.91 dB). El Goertzel no tiene este efecto porque k = 52 es entero con N = 320, así que las amplitudes de los dos campos son comparables entre sí."),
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
 "Tan, L., &amp; Jiang, J. (2019). <i>Digital signal processing: Fundamentals and applications</i> (3.ª ed.). Academic Press.",
]
bibS = ParagraphStyle("bib", parent=bodyL, leftIndent=24, firstLineIndent=-24, fontSize=10.5, leading=14)
S += [Spacer(1, 6), P("<b>Bibliografía</b>", bodyL)] + [P(b, bibS) for b in bib]

doc.build(S)
print("PDF:", os.path.abspath(OUT))
