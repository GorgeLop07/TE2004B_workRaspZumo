"""Genera las ecuaciones del reporte como PNG (mathtext de matplotlib)."""
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
plt.rcParams["mathtext.fontset"] = "stix"; plt.rcParams["font.family"] = "STIXGeneral"
EQ = {
 "dft":    r"$X(k)=\sum_{n=0}^{N-1}x[n]\,e^{-j2\pi kn/N}$",
 "bin":    r"$f_k=\dfrac{k\,F_s}{N}\qquad\Rightarrow\qquad k=\dfrac{F\,N}{F_s}$",
 "clk":    r"$F_s=\dfrac{48\ \mathrm{MHz}}{1+\mathrm{clkdiv}}=\dfrac{48\times10^{6}}{1+5999}=8000\ \mathrm{Hz}$",
 "norm":   r"$x[n]=\dfrac{\mathrm{cuentas}[n]-2048}{2048}\in[-1,\,1)$",
 "hz":     r"$\Delta F=\dfrac{F_s}{N}=\dfrac{8000}{320}=25\ \mathrm{Hz}\qquad T_{bloque}=\dfrac{N}{F_s}=40\ \mathrm{ms}$",
 "w0":     r"$\omega_0=\dfrac{2\pi k}{N}\qquad c=2\cos\omega_0$",
 "rec":    r"$s[n]=x[n]+c\,s[n-1]-s[n-2],\qquad s[-1]=s[-2]=0$",
 "mag":    r"$|X(k)|^{2}=s[N-1]^{2}+s[N-2]^{2}-c\,s[N-1]\,s[N-2]$",
 "H":      r"$\dfrac{1}{1-e^{j\omega_0}z^{-1}}=\dfrac{1-e^{-j\omega_0}z^{-1}}{1-2\cos\omega_0\,z^{-1}+z^{-2}}$",
 "yN":     r"$X(k)=s[N-1]-e^{-j\omega_0}\,s[N-2]$",
 "hann":   r"$w[n]=\dfrac{1}{2}\left(1-\cos\dfrac{2\pi n}{N}\right),\qquad \sum_{n}w[n]=\dfrac{N}{2}$",
 "amp":    r"$x[n]=A\sin(\omega_0 n)\ \Rightarrow\ |X(k)|=\dfrac{A}{2}\sum w[n]=\dfrac{AN}{4}\ \Rightarrow\ A=\dfrac{4\,|X(k)|}{N}$",
 "thr":    r"$\mathrm{umbral}_t=\max\left(0.01,\ \mu_t+6\,\sigma_t\right)$",
 "fly":    r"$a'=a+W_N^{m}\,b,\qquad b'=a-W_N^{m}\,b,\qquad W_N^{m}=e^{-j2\pi m/N}$",
 "dbfs":   r"$X_{dBFS}[k]=20\log_{10}\!\left(\dfrac{2\,|X[k]|}{\sum_n w[n]}\right)$",
 "scal":   r"$L(\delta)=\left|\dfrac{\sin\pi\delta}{\pi\delta\,(1-\delta^{2})}\right|,\quad L(0.4)=0.901\ \Rightarrow\ -0.91\ \mathrm{dB}$",
}
for k, s in EQ.items():
    fig = plt.figure(figsize=(0.1, 0.1)); fig.text(0, 0, s, fontsize=15)
    fig.savefig(f"eq/{k}.png", dpi=300, bbox_inches="tight", pad_inches=0.04, transparent=True); plt.close(fig)
print("ok", len(EQ))
