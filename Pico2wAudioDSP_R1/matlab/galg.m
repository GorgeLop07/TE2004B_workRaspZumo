function [Xk, Ak] = galg(x, k)
% GALG  Algoritmo de Goertzel (un bin de la DFT).
%   Adaptado del Programa 8.20 de: Tan, L. y Jiang, J. (2013). Digital Signal Processing: Fundamentals
%   and Applications (2.a ed.), Academic Press, p. 382. Formulacion: Ecs. (8.70)-(8.74), pp. 377-378.
%   [Xk, Ak] = galg(x, k)
%     x  = vector de entrada (N muestras);  k = indice de frecuencia (bin)
%     Xk = k-esimo coeficiente de la DFT;   Ak = |X(k)|/N (espectro de amplitud de dos lados, Ec. 4.19)
%   Es la misma cuenta que hace goertzel_core() en src/tone_goertzel.c (N+1 iteraciones con x(N)=0).
N = length(x); x = [x 0];
vk = zeros(1, N+3);
for n = 1:N+1
    vk(n+2) = 2*cos(2*pi*k/N)*vk(n+1) - vk(n) + x(n);
end
Xk = vk(N+3) - exp(-2*pi*1j*k/N)*vk(N+2);
Ak = vk(N+3)*vk(N+3) + vk(N+2)*vk(N+2) - 2*cos(2*pi*k/N)*vk(N+3)*vk(N+2);
Ak = sqrt(Ak)/N;
end
