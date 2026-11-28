/*
 * sim_port.c - PC stand-in for an MCU port, for tools/test_bootloader.py.
 *
 * Builds the shared bootloader code (bootloader/common) into a shared
 * library with a simulated flash, CAN FIFO, clock and reset, so the real
 * host tool can be run against the real protocol code with faults
 * injected: lost and duplicated frames, and power cuts in the middle of
 * flash operations.
 *
 * Flash model (STM32F446 sector layout from port_map.h):
 *  - programming can only clear bits; programming a non-blank word with
 *    anything but zeros is counted as a violation
 *  - any erase or program outside the two image slots is a violation
 *  - a power cut during an erase leaves the sector full of garbage
 */
#include <setjmp.h>
#include <stdlib.h>
#include <string.h>
#include "boot_core.h"

#define FLASH_SIZE		0x80000
uint8_t sim_flash[FLASH_SIZE] __attribute__((aligned(8)));

enum {SIM_RUNNING = 0, SIM_RESET = 1, SIM_APP = 2, SIM_POWER_CUT = 3};

static jmp_buf env;
static uint32_t req[2];
static uint32_t now_ms;
static int cut_after = -1;		// flash operations left before the power fails; -1 = never
static int violations;
static int flash_ops;
static int led;

#define RXQ		3				// bxCAN receive FIFO depth
static struct {uint8_t len, data[8];} rxq[RXQ];
static int rx_count;
#define TXQ		64
static struct {uint8_t len, data[8];} txq[TXQ];
static int tx_head, tx_count;

static const uint32_t sector_start[9] = {
	0x08000000, 0x08004000, 0x08008000, 0x0800C000, 0x08010000, 0x08020000, 0x08040000, 0x08060000, 0x08080000
};

static int in_slots(uint32_t addr, uint32_t len){
	return ((addr >= BOOT_MAIN_BASE) && (addr + len <= BOOT_MAIN_BASE + BOOT_SLOT_SIZE))
		|| ((addr >= BOOT_STAGING_BASE) && (addr + len <= BOOT_STAGING_BASE + BOOT_SLOT_SIZE));
}

static int flash_op_cut(void){
	flash_ops++;
	if(cut_after < 0){return 0;}
	if(cut_after == 0){cut_after = -1; return 1;}
	cut_after--;
	return 0;
}

/* ---- port interface ---- */

void port_init(void){}
void port_can_init(uint8_t node_id){(void)node_id;}
uint32_t port_millis(void){return now_ms;}
void port_watchdog_kick(void){}
void port_led(int on){led = on;}
void port_get_uid(uint32_t uid[3]){uid[0] = 0x11111111; uid[1] = 0x22222222; uid[2] = 0x33333333;}

int port_can_recv(uint8_t *data, uint8_t *len){
	if(rx_count == 0){return 0;}
	memcpy(data, rxq[0].data, 8);
	*len = rxq[0].len;
	memmove(&rxq[0], &rxq[1], sizeof(rxq[0])*(RXQ - 1));
	rx_count--;
	return 1;
}

void port_can_send(const uint8_t *data, uint8_t len){
	if(tx_count == TXQ){return;}
	int i = (tx_head + tx_count++) % TXQ;
	txq[i].len = len;
	memcpy(txq[i].data, data, len);
}

int port_flash_erase(uint32_t addr, uint32_t len){
	for(int s = 0; s < 8; s++){
		if((sector_start[s] >= addr + len) || (sector_start[s + 1] <= addr)){continue;}
		uint32_t size = sector_start[s + 1] - sector_start[s];
		uint8_t *p = &sim_flash[sector_start[s] - BOOT_BL_BASE];
		if(!in_slots(sector_start[s], size)){violations++; return -1;}
		if(flash_op_cut()){
			for(uint32_t i = 0; i < size; i++){p[i] = (uint8_t)rand();}
			longjmp(env, SIM_POWER_CUT);
		}
		memset(p, 0xFF, size);
		now_ms += 1000;			// the CPU is stalled for the duration
	}
	return 0;
}

int port_flash_program(uint32_t addr, const uint8_t *data, uint32_t len){
	if(!in_slots(addr, len) || (addr & 7) || (len & 7)){violations++; return -1;}
	for(uint32_t i = 0; i < len; i += 4){
		uint8_t *p = &sim_flash[addr + i - BOOT_BL_BASE];
		uint32_t old, new;
		memcpy(&old, p, 4);
		memcpy(&new, &data[i], 4);
		if(flash_op_cut()){longjmp(env, SIM_POWER_CUT);}
		if((old != 0xFFFFFFFFu) && (new != 0)){violations++;}
		new &= old;
		memcpy(p, &new, 4);
	}
	return 0;
}

uint32_t port_req_read(void){return (req[0] == ~req[1]) ? req[0] : 0;}
void port_req_write(uint32_t value){req[0] = value; req[1] = ~value;}
void port_reset(void){longjmp(env, SIM_RESET);}
void port_jump(uint32_t base){(void)base; longjmp(env, SIM_APP);}

/* ---- test harness interface ---- */

uint8_t *sim_flash_ptr(void){return sim_flash;}
void sim_flash_clear(void){memset(sim_flash, 0xFF, FLASH_SIZE);}
int sim_violations(void){return violations;}
int sim_flash_ops(void){return flash_ops;}
void sim_cut_after(int ops){cut_after = ops;}
void sim_set_req(uint32_t value){port_req_write(value);}
uint32_t sim_get_req(void){return port_req_read();}
void sim_scramble_ram(void){req[0] = (uint32_t)rand(); req[1] = (uint32_t)rand();}
uint32_t sim_now(void){return now_ms;}
int sim_node_id(void){return boot.node_id;}
int sim_mode(void){return boot.mode;}

/* Run the bootloader from reset, as main() does on the target.  Returns
 * SIM_RUNNING once it is sitting in its poll loop, or how it left */
int sim_boot(void){
	int r = setjmp(env);
	if(r){return r;}
	rx_count = 0;
	tx_count = 0;				// a reset loses anything not yet sent
	boot_early();
	port_init();
	boot.node_id = boot_config_node_id();
	port_can_init(boot.node_id);
	boot_startup();
	return SIM_RUNNING;
}

int sim_poll(uint32_t advance_ms){
	int r = setjmp(env);
	if(r){return r;}
	now_ms += advance_ms;
	boot_poll();
	return SIM_RUNNING;
}

/* Frame arriving at the node.  Returns 0 if the FIFO was full (frame lost) */
int sim_can_rx(const uint8_t *data, int len){
	if(rx_count == RXQ){return 0;}
	rxq[rx_count].len = (uint8_t)len;
	memcpy(rxq[rx_count].data, data, (size_t)len);
	rx_count++;
	return 1;
}

int sim_can_tx(uint8_t *data){
	if(tx_count == 0){return -1;}
	int len = txq[tx_head].len;
	memcpy(data, txq[tx_head].data, (size_t)len);
	tx_head = (tx_head + 1) % TXQ;
	tx_count--;
	return len;
}
