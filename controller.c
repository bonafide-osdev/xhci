//              ---- controller.c ----
// this source code (making up part of the xhci driver)
// is copyright 2008 ScottNZ LTD, ALL RIGHTS RESERVED
// this code is covered by the BGL (BFOS Global License)

// Starting a controller, and its two threads: one for its interrupts, and the worker, which does all that has to wait
// for something

#include "stdlib.h"
#include "extra/threads.h"

#include "xhci.h"

#define THREAD_STACK 0x4000
#define MAX_SCRATCHPADS (PAGE / sizeof(u64))

u64 now(void){
	u64 time = 0;
	get_time(&time);
	return time;
}

// Wait until none of these bits are set. (ms is roughly how long)
static bool wait_clear(volatile u8 *part, u32 which, u32 bits, u32 ms){
	for(u32 waited = 0; get(part, which) & bits; waited += 10){
		if(waited >= ms){
			return false;
		}
		thread_sleep(10);
	}
	return true;
}

// The BIOS could be using it, to pretend that there's a PS/2 keyboard
static void take_from_bios(struct controller *c, u32 at){
	set(c->capability, at, get(c->capability, at) | LEGACY_OS);
	if(!wait_clear(c->capability, at, LEGACY_BIOS, 1000)){
		printf("XHCI: the BIOS still has controller %u, but we need it\n", (unsigned)c->number);
		set(c->capability, at, get(c->capability, at) & ~LEGACY_BIOS);
	}
	set(c->capability, at + LEGACY_CONTROL, (get(c->capability, at + LEGACY_CONTROL) & LEGACY_CONTROL_KEEP) | LEGACY_CONTROL_CLEAR);
}

static void look_at_extended(struct controller *c){
	u32 at = HCC1_EXTENDED(get(c->capability, CAP_HCC1));
	for(int count = 0; at != 0 && at + 0x10 <= c->size && count < 64; count++){
		const u32 e = get(c->capability, at);
		if(EXTENDED_ID(e) == EXTENDED_LEGACY){
			take_from_bios(c, at);
		}else if(EXTENDED_ID(e) == EXTENDED_PROTOCOL && PROTOCOL_MAJOR(e) >= 3){
			const u32 ports = get(c->capability, at + PROTOCOL_PORTS);
			for(u32 i = 0; i < PROTOCOL_COUNT(ports); i++){
				const u32 port = PROTOCOL_FIRST(ports) + i;
				c->super_ports |= (port <= MAX_PORTS) ? 1u << port : 0;
			}
		}
		at = (EXTENDED_NEXT(e) != 0) ? at + EXTENDED_NEXT(e) * 4 : 0;
	}
}

static bool reset(struct controller *c){
	set(c->operational, OP_COMMAND, get(c->operational, OP_COMMAND) & ~COMMAND_RUN);
	for(int tries = 0; !(get(c->operational, OP_STATUS) & STATUS_HALTED) && tries < 10; tries++){
		thread_sleep(10);
	}
	set(c->operational, OP_COMMAND, COMMAND_RESET);
	return wait_clear(c->operational, OP_COMMAND, COMMAND_RESET, 1000) && wait_clear(c->operational, OP_STATUS, STATUS_NOT_READY, 1000);
}

// Some memory that's only for the controller
static bool give_scratchpads(struct controller *c){
	const u32 count = PARAMS2_SCRATCHPADS(get(c->capability, CAP_PARAMS2));
	struct memory list, page;
	if(count == 0){
		return true;
	}
	if(count > MAX_SCRATCHPADS || !memory_get(&list, PAGE)){
		return false;
	}
	for(u32 i = 0; i < count; i++){
		if(!memory_get(&page, PAGE)){
			return false;
		}
		((u64 *)list.at)[i] = page.physical;
	}
	((u64 *)c->contexts.at)[0] = list.physical;
	return true;
}

static bool give_memory(struct controller *c){
	if(!memory_get(&c->contexts, (MAX_SLOTS + 1) * sizeof(u64)) || !give_scratchpads(c) || !ring_make(&c->commands)
			|| !memory_get(&c->events.memory, PAGE) || !memory_get(&c->table, PAGE)){
		return false;
	}
	c->events.trbs = c->events.memory.at;
	c->events.cycle = 1;
	((u64 *)c->table.at)[0] = c->events.memory.physical;
	((u64 *)c->table.at)[1] = RING_LENGTH;
	set(c->operational, OP_CONFIG, c->slots);
	set64(c->operational, OP_CONTEXTS, c->contexts.physical);
	set64(c->operational, OP_COMMAND_RING, ring_where(&c->commands));
	set(c->runtime, RUN_INTERRUPTER + INTERRUPTER_TABLE_SIZE, 1);
	set64(c->runtime, RUN_INTERRUPTER + INTERRUPTER_DEQUEUE, c->events.memory.physical | DEQUEUE_BUSY);
	set64(c->runtime, RUN_INTERRUPTER + INTERRUPTER_TABLE, c->table.physical);
	return true;
}

static void interrupts(void *param){
	struct controller *c = param;
	while(wait_irq(c->irq)){
		const u32 status = get(c->operational, OP_STATUS);
		if(status == 0xFFFFFFFF){
			printf("XHCI: controller %u is gone\n", (unsigned)c->number);
			return;
		}
		if(!(status & STATUS_INTERRUPT)){
			continue; // (it was for another device)
		}
		pthread_mutex_lock(&c->lock);
		set(c->operational, OP_STATUS, STATUS_INTERRUPT);
		set(c->runtime, RUN_INTERRUPTER + INTERRUPTER_MANAGEMENT, MANAGEMENT_ENABLE | MANAGEMENT_PENDING);
		handle_events(c);
		pthread_mutex_unlock(&c->lock);
	}
	printf("XHCI: FAILURE, can't wait for IRQ %u\n", c->irq);
}

// Once every controller has looked at its ports, anything that was there before we were started again and isn't now
// has been unplugged
static void looked(struct controller *me){
	bool all = true;
	me->looked = true;
	for(const struct controller *c = controllers; c != NULL; c = c->next){
		all = all && (c->looked || c->failed);
	}
	if(all){
		printf("XHCI: finished looking\n");
		devmgr_bus_device_gone(&bus, DEVMGR_REST);
	}
}

static void worker(void *param){
	struct controller *c = param;
	pthread_mutex_lock(&c->lock);
	while(1){
		c->work = false;
		handle_events(c);
		if(get(c->operational, OP_STATUS) & (STATUS_HOST_ERROR | STATUS_ERROR)){
			printf("XHCI: controller %u has stopped working\n", (unsigned)c->number);
			abort(); // (then we're started again, and that resets it)
		}
		if(c->ports_changed != 0){
			root_look(c);
		}
		for(u32 slot = 1; slot <= MAX_SLOTS; slot++){
			if(c->devices[slot] != NULL){
				transfers_look_after(c->devices[slot]);
				interfaces_look_after(c->devices[slot]);
			}
			if(c->devices[slot] != NULL && c->devices[slot]->hub != NULL){
				hub_look(c->devices[slot]); // (this can't remove the hub itself)
			}
		}
		if(!c->work && !c->looked){
			looked(c);
		}
		wait_a_while(c, transfers_have_ends(c) ? 50 : 1000);
	}
}

static bool start(struct controller *c){
	c->capability = palloc(c->base, (c->size + PAGE - 1) & ~(size_t)(PAGE - 1));
	if(c->capability == NULL || get(c->capability, CAP_LENGTH) == 0xFFFFFFFF){
		printf("XHCI: FAILURE getting controller %u's registers\n", (unsigned)c->number);
		return false;
	}
	const u32 length = get(c->capability, CAP_LENGTH), params = get(c->capability, CAP_PARAMS1);
	c->operational = c->capability + (length & 0xFF);
	c->doorbells = (volatile u32 *)(c->capability + (get(c->capability, CAP_DOORBELLS) & ~3u));
	c->runtime = c->capability + (get(c->capability, CAP_RUNTIME) & ~31u);
	c->ports = (PARAMS1_PORTS(params) < MAX_PORTS) ? PARAMS1_PORTS(params) : MAX_PORTS;
	c->slots = (PARAMS1_SLOTS(params) < MAX_SLOTS) ? PARAMS1_SLOTS(params) : MAX_SLOTS;
	c->context_size = (get(c->capability, CAP_HCC1) & HCC1_BIG_CONTEXTS) ? 64 : 32;
	look_at_extended(c);
	if(!reset(c) || !(get(c->operational, OP_PAGE_SIZE) & 1)){
		printf("XHCI: FAILURE resetting controller %u\n", (unsigned)c->number);
		return false;
	}
	devmgr_dev_was_reset(c->device);
	if(!give_memory(c)){
		printf("XHCI: no memory for controller %u\n", (unsigned)c->number);
		return false;
	}
	printf("XHCI: controller %u is version %x.%02x, with %u ports, %u devices, and IRQ %u\n", (unsigned)c->number,
		(unsigned)(length >> 24), (unsigned)(length >> 16 & 0xFF), (unsigned)c->ports, (unsigned)c->slots, c->irq);
	return true;
}

bool controller_start(struct controller *c){
	pthread_mutex_init(&c->lock, NULL);
	pthread_cond_init(&c->happened, NULL);
	if(!start(c)){
		return false;
	}
	if(create_thread(interrupts, c, THREAD_STACK).id == CAP_ALL){
		printf("XHCI: FAILURE making a thread\n");
		return false;
	}
	set(c->runtime, RUN_INTERRUPTER + INTERRUPTER_MODERATION, 0); // (don't wait for more)
	set(c->runtime, RUN_INTERRUPTER + INTERRUPTER_MANAGEMENT, MANAGEMENT_ENABLE | MANAGEMENT_PENDING);
	set(c->operational, OP_COMMAND, COMMAND_RUN | COMMAND_INTERRUPTS);
	for(u32 port = 1; port <= c->ports; port++){
		set(c->operational, OP_PORT(port), PORT_POWER);
	}
	thread_sleep(100); // (until they know what's there)
	pthread_mutex_lock(&c->lock);
	c->ports_changed = ~1u; // (so they're all looked at)
	c->ready = true;
	pthread_mutex_unlock(&c->lock);
	if(create_thread(worker, c, THREAD_STACK).id == CAP_ALL){
		printf("XHCI: FAILURE making a thread\n");
		return false;
	}
	return true;
}
