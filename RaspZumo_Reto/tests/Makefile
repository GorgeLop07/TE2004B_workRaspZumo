# Host (PC) unit tests: compiles the firmware sources against small stubs. `make test` writes results/*.txt
Z = ../Zumo2040_RouteSoundNav
D = ../Pico2w_PositioningAudio_CAN/dsp
CFLAGS = -O2 -Wall -D_GNU_SOURCE

unit_zumo: unit_zumo.c $(Z)/odometry.c $(Z)/path.c $(Z)/gradient.c $(Z)/drive.c $(Z)/pose_est.c $(Z)/goto.c $(Z)/graymap.c $(Z)/localize.c
	gcc $(CFLAGS) -Istubs -I$(Z) -I../common/can_protocol -o $@ $^ -lm
unit_dsp: unit_dsp.c $(D)/dsp_runtime.c
	gcc $(CFLAGS) -I$(D) -o $@ $^ -lm
test: unit_zumo unit_dsp
	mkdir -p results
	./unit_zumo | tee results/unit_zumo.txt
	./unit_dsp | tee results/unit_dsp.txt
clean:
	rm -f unit_zumo unit_dsp
