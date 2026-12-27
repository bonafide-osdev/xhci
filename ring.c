//              ---- ring.c ----
// this source code (making up part of the xhci driver)
// is copyright 2008 ScottNZ LTD, ALL RIGHTS RESERVED
// this code is covered by the BGL (BFOS Global License)

// Rings: we add what the controller should do to one, and it adds what's happened to another. Neither has to wait for
// the other, as each entry says whose it is

#include "string.h"
#include <time.h>
#include <sys/time.h>

#include "xhci.h"

#define COMMAND_TIME (5 * SECOND)
#define LINK (RING_LENGTH - 1) // (the last entry sends it back to the first)

bool ring_make(struct ring *r){
	if(!memory_get(&r->memory, PAGE)){
		return false;
	}
	r->trbs = r->memory.at;
	r->at = 0;
	r->cycle = 1;
	r->trbs[LINK].parameter = r->memory.physical;
	return true;
}

// (the controller can have it once its cycle bit's right, so that's last)
static void give(volatile struct trb *t, u32 control){
	__atomic_store_n(&t->control, control, __ATOMIC_RELEASE);
}

void ring_add(struct ring *r, u64 parameter, u32 status, u32 control){
	volatile struct trb *t = &r->trbs[r->at];
	t->parameter = parameter;
	t->status = status;
	give(t, control | r->cycle);
	if(++r->at == LINK){
		give(&r->trbs[LINK], TRB_TYPE(TRB_LINK) | TRB_TOGGLE | r->cycle);
		r->at = 0;
		r->cycle ^= 1;
	}
}

u64 ring_where(const struct ring *r){
	return (r->memory.physical + r->at * sizeof(struct trb)) | r->cycle;
}

void wake(struct controller *c){
	c->work = true;
	pthread_cond_broadcast(&c->happened);
}

void wait_for(struct controller *c, u32 ms){
	struct timeval time;
	gettimeofday(&time, NULL);
	const u64 us = time.tv_usec + (u64)ms * 1000;
	const struct timespec until = { .tv_sec = time.tv_sec + us / 1000000, .tv_nsec = us % 1000000 * 1000 };
	pthread_cond_timedwait(&c->happened, &c->lock, &until);
}

void wait_a_while(struct controller *c, u32 ms){
	if(!c->work){
		wait_for(c, ms);
	}
}

u32 command(struct controller *c, u64 parameter, u32 status, u32 control){
	const u64 end = now() + COMMAND_TIME;
	c->command_done = false;
	ring_add(&c->commands, parameter, status, control);
	c->doorbells[0] = 0;
	while(!c->command_done){
		if(now() > end){
			printf("XHCI: controller %u didn't answer a command (%u)\n", (unsigned)c->number, (unsigned)TRB_GET_TYPE(control));
			return 0;
		}
		wait_for(c, 20);
		handle_events(c); // (in case an interrupt's lost)
	}
	return c->command_code;
}

static void handle_event(struct controller *c, const struct trb *t){
	switch(TRB_GET_TYPE(t->control)){
		case TRB_TRANSFER_EVENT:
			transfer_event(c, t);
			break;
		case TRB_COMMAND_EVENT:
			c->command_code = EVENT_CODE(t->status);
			c->command_slot = EVENT_SLOT(t->control);
			c->command_done = true;
			pthread_cond_broadcast(&c->happened);
			break;
		case TRB_PORT_EVENT:
			c->ports_changed |= 1u << ((t->parameter >> 24) & 0x1F);
			wake(c);
			break;
		default:
			break; // (such as its clock starting again)
	}
}

void handle_events(struct controller *c){
	struct ring *r = &c->events;
	bool any = false;
	while(1){
		volatile struct trb *t = &r->trbs[r->at];
		const u32 control = __atomic_load_n(&t->control, __ATOMIC_ACQUIRE);
		if((control & TRB_CYCLE) != r->cycle){
			break;
		}
		const struct trb event = { t->parameter, t->status, control };
		if(++r->at == RING_LENGTH){ // (this one doesn't have a link)
			r->at = 0;
			r->cycle ^= 1;
		}
		any = true;
		handle_event(c, &event);
	}
	if(any){
		set64(c->runtime, RUN_INTERRUPTER + INTERRUPTER_DEQUEUE, (r->memory.physical + r->at * sizeof(struct trb)) | DEQUEUE_BUSY);
	}
}
