#ifndef DEBUG_BENCH_H
#define DEBUG_BENCH_H

#include <stdint.h>

void DebugBench_Init(void);
void DebugBench_Run(uint32_t now);
void DebugBench_ControlTick(uint32_t now);

#endif
