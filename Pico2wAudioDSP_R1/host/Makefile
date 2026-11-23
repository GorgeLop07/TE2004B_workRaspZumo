# Prueba en PC de la Revision 1 (mismo codigo de src/ que corre en la Pico)
CC = gcc
r1_test: r1_test.c ../src/tone_goertzel.c ../src/fft.c ../src/tone_goertzel.h ../src/fft.h ../src/dsp_config.h
	$(CC) -std=c11 -O2 -Wall -Wextra -I../src -o r1_test r1_test.c ../src/tone_goertzel.c ../src/fft.c -lm
test: r1_test
	./r1_test | tee ../docs/r1_test_log.txt
clean:
	rm -f r1_test

# Simulacion del canal del microfono (modelo supuesto; no es una medicion fisica)
r1_sim: r1_sim.c ../src/tone_goertzel.c ../src/tone_goertzel.h ../src/dsp_config.h
	$(CC) -std=c11 -O2 -Wall -Wextra -I../src -o r1_sim r1_sim.c ../src/tone_goertzel.c -lm
sim: r1_sim
	./r1_sim | tee ../docs/r1_sim_log.txt
