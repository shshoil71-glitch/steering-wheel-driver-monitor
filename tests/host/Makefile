# 판단 로직 PC 시험: 펌웨어 소스(ppg_monitor.c, dual_grip.c)를 HAL 없이 그대로 컴파일
FW      := ../../firmware/Core
CC      ?= gcc
CFLAGS  := -std=c11 -O2 -Wall -Wextra -Wno-unused-parameter -I$(FW)/Inc -I. -D_DEFAULT_SOURCE
SRCS    := test_main.c ppg_synth.c $(FW)/Src/ppg_monitor.c $(FW)/Src/dual_grip.c
TRACE   := trace_main.c ppg_synth.c $(FW)/Src/ppg_monitor.c

all: test_runner

test_runner: $(SRCS)
	$(CC) $(CFLAGS) -o $@ $(SRCS) -lm

trace: $(TRACE)
	$(CC) $(CFLAGS) -o ppg_trace $(TRACE) -lm

test: test_runner
	./test_runner

clean:
	rm -f test_runner ppg_trace *.csv

.PHONY: all test trace clean
