"""Genera las ecuaciones del reporte como PNG (mathtext de matplotlib)."""
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
plt.rcParams["mathtext.fontset"] = "stix"; plt.rcParams["font.family"] = "STIXGeneral"
EQ = {
 "dft":    r"$X(k)=\sum_{n=0}^{N-1}x[n]\,e^{-j2\pi kn/N}$",
 "bin":    r"$f_k=\dfrac{k\,F_s}{N}\qquad\Rightarrow\qquad k=\dfrac{F\,N}{F_s}$",
 "clk":    r"$F_s=\dfrac{48\ \mathrm{MHz}}{1+\mathrm{clkdiv}}=\dfrac{48\times10^{6}}{1+5999}=8000\ \mathrm{Hz}$",
 "A78":    r"$A_k=\dfrac{2}{N}\sqrt{|X(k)|^{2}}\qquad(\mathrm{sin\ ventana})$",
 "snr":    r"$\mathrm{SNR}_{dB}=1.76+6.02\,m\ \ \Rightarrow\ \ m=12:\ 74.0\ \mathrm{dB}$",
 "quant":  r"$\Delta=\dfrac{x_{max}-x_{min}}{2^{m}},\qquad E\left(e_q^{2}\right)=\dfrac{\Delta^{2}}{12}$",
 "norm":   r"$x[n]=\dfrac{\mathrm{cuentas}[n]-2048}{2048}\in[-1,\,1)$",
 "hz":     r"$\Delta F=\dfrac{F_s}{N}=\dfrac{8000}{320}=25\ \mathrm{Hz}\qquad T_{bloque}=\dfrac{N}{F_s}=40\ \mathrm{ms}$",
 "w0":     r"$\omega_0=\dfrac{2\pi k}{N}\qquad c=2\cos\omega_0$",
 "rec":    r"$v_k(n)=2\cos\left(\dfrac{2\pi k}{N}\right)v_k(n-1)-v_k(n-2)+x(n),\quad n=0,1,\ldots,N$",
 "mag":    r"$|X(k)|^{2}=v_k^{2}(N)+v_k^{2}(N-1)-2\cos\left(\dfrac{2\pi k}{N}\right)v_k(N)\,v_k(N-1)$",
 "H":      r"$H_k(z)=\dfrac{Y_k(z)}{X(z)}=\dfrac{1-W_N^{k}z^{-1}}{1-2\cos\left(\dfrac{2\pi k}{N}\right)z^{-1}+z^{-2}},\qquad W_N^{k}=e^{-j2\pi k/N}$",
 "yN":     r"$y_k(n)=v_k(n)-W_N^{k}\,v_k(n-1),\qquad X(k)=y_k(N),\qquad v_k(-2)=v_k(-1)=0,\ x(N)=0$",
 "hann":   r"$w[n]=0.5-0.5\cos\dfrac{2\pi n}{N-1},\quad 0\leq n\leq N-1,\qquad \sum_{n}w[n]=\dfrac{N-1}{2}$",
 "amp":    r"$x[n]=A\sin(\omega_0 n)\ \Rightarrow\ |X(k)|\approx\dfrac{A}{2}\sum_{n}w[n]\ \Rightarrow\ A=\dfrac{2\,|X(k)|}{\sum_{n}w[n]}=\dfrac{4\,|X(k)|}{N-1}$",
 "thr":    r"$\mathrm{umbral}_t=\max\left(0.01,\ \mu_t+6\,\sigma_t\right)$",
 "fly":    r"$a'=a+W_N^{m}\,b,\qquad b'=a-W_N^{m}\,b,\qquad W_N^{m}=e^{-j2\pi m/N}$",
 "dbfs":   r"$X_{dBFS}[k]=20\log_{10}\!\left(\dfrac{2\,|X[k]|}{\sum_n w[n]}\right)$",
 "scal":   r"$L(\delta)=\left|\dfrac{\sin\pi\delta}{\pi\delta\,(1-\delta^{2})}\right|,\quad L(0.4)=0.901\ \Rightarrow\ -0.91\ \mathrm{dB}$",
}
for k, s in EQ.items():
    fig = plt.figure(figsize=(0.1, 0.1)); fig.text(0, 0, s, fontsize=15)
    fig.savefig(f"eq/{k}.png", dpi=300, bbox_inches="tight", pad_inches=0.04, transparent=True); plt.close(fig)
print("ok", len(EQ))
