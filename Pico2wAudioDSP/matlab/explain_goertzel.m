%EXPLAIN_GOERTZEL  Goertzel y "bins" paso a paso, con los parametros reales del proyecto.
%   Ejecuta:  explain_goertzel
%   Todo esta escrito a mano (sin goertzel(), sin fft() en el calculo de Goertzel):
%   fft() solo se usa al final para COMPARAR. Es la misma cuenta que hace
%   r1/tone_goertzel.c en la Pico.
P = dsp_params();  Fs = P.Fs;  N = P.N;  T = P.tones;
here = fileparts(mfilename('fullpath'));  if ~exist(fullfile(here,'out'),'dir'), mkdir(fullfile(here,'out')); end

fprintf('\n=== PASO 1: que es un bin ===\n');
fprintf('Un bloque tiene N = %d muestras = %.0f ms (Fs = %d Hz).\n', N, 1000*N/Fs, Fs);
fprintf('La DFT da N numeros X(k); el bin k esta en la frecuencia  f = k*Fs/N,  separados dF = Fs/N = %.2f Hz.\n', Fs/N);
for i = 1:numel(T)
    k = T(i)*N/Fs;
    fprintf('  campo %d: %6.0f Hz -> k = F*N/Fs = %.3f   (%.0f ciclos completos caben en el bloque)  %s\n', i, T(i), k, k, ...
            ternary(abs(k-round(k))<1e-9, 'k ENTERO: sin fuga', 'k NO entero: habria fuga'));
end

fprintf('\n=== PASO 2: Goertzel a mano con un ejemplo diminuto (N=8, tono de 1 ciclo, k=1) ===\n');
n8 = 8; k8 = 1; x8 = cos(2*pi*k8*(0:n8-1)/n8);  c8 = 2*cos(2*pi*k8/n8);
s = zeros(1,n8); s1 = 0; s2 = 0;
for n = 1:n8
    s(n) = x8(n) + c8*s1 - s2;        % s[n] = x[n] + c s[n-1] - s[n-2]
    s2 = s1; s1 = s(n);
end
fprintf('c = 2cos(2*pi*k/N) = %.4f\n', c8);
fprintf('x[n] = %s\n', sprintf('%7.3f', x8));
fprintf('s[n] = %s\n', sprintf('%7.3f', s));
sN = s(end); sN1 = s(end-1);
X2 = sN^2 + sN1^2 - c8*sN*sN1;
fprintf('|X(k)|^2 = s[N]^2 + s[N-1]^2 - c*s[N]*s[N-1] = %.3f -> |X| = %.3f = N/2 -> A = 2|X|/N = %.3f\n', X2, sqrt(X2), 2*sqrt(X2)/n8);

fprintf('\n=== PASO 3: nuestro caso real (Hann, N=%d) -> Goertzel vs DFT directa vs fft ===\n', N);
A = [0.30 0.15];  dc = 0.03;                           % amplitudes de A y B y offset del ADC
n = (0:N-1);
x = dc + A(1)*sin(2*pi*T(1)*n/Fs + 0.4) + A(2)*sin(2*pi*T(2)*n/Fs + 1.1);
xq = round((x*2048))/2048;                              % cuantizado a 12 bits como el ADC
xz = xq - mean(xq);                                     % se resta la media del bloque
w  = 0.5 - 0.5*cos(2*pi*n/N);                           % Hann
Xfft = fft(xz .* w);
fprintf('%-10s %-10s %-18s %-18s %-18s\n', 'campo', 'amp real', 'Goertzel (a mano)', 'DFT directa', 'fft()');
for i = 1:numel(T)
    k = round(T(i)*N/Fs);
    a_g = local_goertzel(xz .* w, k, N);                % recursion
    Xk  = sum((xz .* w) .* exp(-1j*2*pi*k*n/N));        % definicion de la DFT en un bin
    a_d = 4*abs(Xk)/N;
    a_f = 4*abs(Xfft(k+1))/N;                           % +1: MATLAB indexa desde 1
    fprintf('%-10d %-10.3f %-18.5f %-18.5f %-18.5f\n', i, A(i), a_g, a_d, a_f);
end
fprintf('Costo: Goertzel = %d MAC por tono y bloque; DFT directa = %d multiplicaciones complejas por bin.\n', N, N);

fprintf('\n=== Figura m10_goertzel.png ===\n');
fig = figure('Color','w','Position',[50 50 1250 800], 'Visible', 'off');

% (1) la recursion "acumulando" cuando hay resonancia
subplot(2,2,1); hold on; grid on;
k1 = round(T(1)*N/Fs);  c = 2*cos(2*pi*k1/N);
for f = [T(1) T(1)+Fs/N T(1)+3*Fs/N]
    xx = sin(2*pi*f*n/Fs);  sr = zeros(1,N); a1 = 0; a2 = 0;
    for m = 1:N, sr(m) = xx(m) + c*a1 - a2; a2 = a1; a1 = sr(m); end
    plot(n, sr, 'DisplayName', sprintf('entrada %.0f Hz (%+.0f bins)', f, (f-T(1))*N/Fs));
end
xlabel('n (muestra)'); ylabel('s[n]'); title(sprintf('Resonador del bin %d (%.0f Hz), sin ventana', k1, T(1)));
legend('Location','northwest'); text(0.02,0.04,'en resonancia s[n] crece sin limite; fuera, mucho menos','Units','normalized','FontSize',8);

% (2) la regla de bins sobre la senal real
subplot(2,2,2); hold on; grid on;
kk = 0:N/2;  Ak = 4*abs(Xfft(kk+1))/N;
stem(kk*Fs/N, 20*log10(Ak+1e-9), 'Marker','.', 'BaseValue', -120);
for i = 1:numel(T), xline(T(i), 'r--', sprintf('campo %d', i)); end
xlabel('Frecuencia del bin  f = k Fs/N  [Hz]'); ylabel('amplitud [dBFS]'); ylim([-120 0]);
title(sprintf('Los %d bins utiles (cada %.0f Hz), Hann', N/2+1, Fs/N));

% (3) fuga espectral: k entero vs no entero, sin ventana vs Hann
subplot(2,2,3); hold on; grid on;
kz = 34:46;
fl = {T(1), T(1)+0.5*Fs/N};  nm = {'k entero (1000 Hz)', 'k = 40.5 (1012.5 Hz)'};
for j = 1:2
    xs = sin(2*pi*fl{j}*n/Fs);
    Xr = fft(xs);      Xh = fft(xs .* w);
    plot(kz, 20*log10(2*abs(Xr(kz+1))/N + 1e-9), 'o-', 'DisplayName', ['sin ventana, ' nm{j}]);
    plot(kz, 20*log10(2*abs(Xh(kz+1))/sum(w) + 1e-9), 's--', 'DisplayName', ['Hann, ' nm{j}]);
end
xlabel('bin k'); ylabel('amplitud [dBFS]'); ylim([-140 5]); title('Fuga espectral alrededor del bin 40'); legend('Location','south','FontSize',7);

% (4) un bin visto como filtro: respuesta del Goertzel a una senoide de frecuencia f
subplot(2,2,4); hold on; grid on;
fs_sweep = (T(1)-250):2:(T(2)+250);
for i = 1:numel(T)
    k = round(T(i)*N/Fs); r = zeros(size(fs_sweep));
    for q = 1:numel(fs_sweep), r(q) = local_goertzel(sin(2*pi*fs_sweep(q)*n/Fs) .* w, k, N); end
    plot(fs_sweep, 20*log10(r + 1e-9), 'DisplayName', sprintf('bin %d (%.0f Hz)', k, T(i)));
end
xlabel('Frecuencia de entrada [Hz]'); ylabel('lectura del bin [dBFS]'); ylim([-80 3]);
title('Cada bin es un filtro pasabanda (Hann, ancho ~ 4 bins = 100 Hz)'); legend('Location','south');

exportgraphics(fig, fullfile(here,'out','m10_goertzel.png'), 'Resolution', 130);
fprintf('  guardada: %s\n', fullfile(here,'out','m10_goertzel.png'));
close(fig);

function a = local_goertzel(xw, k, N)
% Goertzel de UN bin sobre un bloque ya ventaneado. Devuelve la amplitud pico para Hann (A = 4|X|/N).
    c = 2*cos(2*pi*k/N);  s1 = 0; s2 = 0;
    for m = 1:N
        s0 = xw(m) + c*s1 - s2;      % recursion de Goertzel
        s2 = s1; s1 = s0;
    end
    p = s1^2 + s2^2 - c*s1*s2;       % |X(k)|^2
    a = 4*sqrt(max(p,0))/N;
end

function s = ternary(c, a, b)
    if c, s = a; else, s = b; end
end
