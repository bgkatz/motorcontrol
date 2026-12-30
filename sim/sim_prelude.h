/* Force-included ahead of every firmware source in the PC build: the
 * firmware's console output goes to the simulation, not to stdout, which
 * carries the test results. */
#ifndef SIM_PRELUDE_H
#define SIM_PRELUDE_H
#include <stdio.h>
int sim_printf(const char *fmt, ...);
#define printf(...) sim_printf(__VA_ARGS__)
#endif
