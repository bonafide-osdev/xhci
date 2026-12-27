//              ---- xhci.h ----
// this source code (making up part of the xhci driver)
// is copyright 2008 ScottNZ LTD, ALL RIGHTS RESERVED
// this code is covered by the BGL (BFOS Global License)

#ifndef xhci_h
#define xhci_h

#include <pthread.h>
#include "stdio.h"
#include "sys/types.h"
#include "sys/cap.h"
#include "sys/os.h"
#include "devmgr/devmgr.h"
#include "usb/usb.h"

#include "registers.h"

#define PAGE 4096
#define MAX_SLOTS 64 // how many devices there can be
#define MAX_PORTS 31 // (on the controller. See DEVICE_ID)
#define MAX_CONTROLLERS 8
#define MAX_INTERFACES 16
#define MAX_DEPTH 5 // how many hubs there can be between a device and the controller
#define MAX_HUB_PORTS 15
#define TRIES 3 // how often to reset something that doesn't answer
#define CONTROL_ENDPOINT_NUMBER 1 // what the controller calls endpoint 0
#define ENDPOINT_NUMBER(address) (((address) & 0xF) * 2 + (((address) & USB_IN) ? 1 : 0))

// Memory that the controller uses too: some pages, all together
struct memory {
	void *at;
	u32 physical;
	u32 pages;
};

#define RING_LENGTH (PAGE / sizeof(struct trb))
struct ring {
	struct memory memory;
	volatile struct trb *trbs;
	u32 at; // where the next one goes, or comes from
	u32 cycle;
};

struct device;

typedef enum {
	endpoint_ready,
	endpoint_running, // the controller has a transfer
	endpoint_broken, // the transfer went wrong, and the worker has to make the endpoint work again
	endpoint_late, // it's taken too long (or nobody wants it now), so the worker has to stop it
} endpoint_state;

// One of a device's endpoints. It does one transfer at a time
struct endpoint {
	bool exists;
	u8 number; // (ENDPOINT_NUMBER)
	u8 address;
	u32 max; // how much its buffer has room for
	endpoint_state state;
	u32 type, packet, burst, interval; // (for its context)
	struct ring ring;
	struct memory buffer; // a usb_answer, and its data
	// The transfer
	cap_id from; // whose it is (0: ours, and then done says when)
	u32 tag;
	bool in;
	u32 length, missing; // how much was asked for, and how much of it there wasn't
	u64 ends; // (0: never)
	usb_status status; // (why it's broken, or late)
	usb_status result; // (one of ours)
	bool done;
	cap_id clear_from; // its driver wants it to start again (0: it doesn't), and then this is answered
	u32 clear_tag;
};

// Part of a device: what devmgr calls a device
struct interface {
	bool told; // does devmgr know about it ?
	u32 id; // our id for it
	cap_id driver; // (0: there isn't one)
	bool off; // that's ended, so its transfers have to stop
	devmgr_bus_get_info asked; // (and then this is answered)
	usb_about about;
};

struct hub {
	u32 ports;
	u32 changed; // which ports have something new (a bit for each. 0 is the hub itself)
	u32 think; // how long it takes to talk to slow devices
	bool is_super;
	bool failed; // it won't say
};

struct device {
	struct controller *controller;
	struct device *parent; // the hub that it's connected to (NULL: it's the controller)
	u32 port; // which of its ports
	u32 root_port;
	u32 route; // the ports on the way there, for the controller
	u32 depth; // how many hubs there are before it
	u32 slot;
	u32 speed;
	struct memory contexts; // what the controller knows
	struct memory input; // and what we tell it
	struct endpoint endpoints[32]; // (by number)
	u32 last; // the last one's number
	struct interface interfaces[MAX_INTERFACES];
	struct hub *hub; // (NULL: it isn't one)
	bool gone;
};

struct controller {
	struct controller *next;
	u32 device; // devmgr's id for it
	u32 number;
	u64 base, size;
	u8 irq;
	bool is_high; // its registers are above 4 GB
	bool ready, failed;
	bool looked; // has the worker looked at all of its ports ?
	volatile u8 *capability, *operational, *runtime;
	volatile u32 *doorbells;
	u32 ports, slots;
	u32 context_size;
	u32 super_ports; // (a bit for each)

	pthread_mutex_t lock; // (for everything here, and in its devices)
	pthread_cond_t happened; // the worker has something to do, or what it's waiting for is done
	bool work;
	struct memory contexts, table;
	struct ring commands, events;
	bool command_done;
	u32 command_code, command_slot;
	u32 ports_changed;
	struct device *devices[MAX_SLOTS + 1]; // (by slot)
};

extern struct controller *controllers;
extern devmgr_bus_ids bus;

// Registers. (The 64-bit ones are written in halves, as some controllers can't do more)
static inline u32 get(volatile u8 *part, u32 which){
	return *(volatile u32 *)(part + which);
}

static inline void set(volatile u8 *part, u32 which, u32 value){
	*(volatile u32 *)(part + which) = value;
}

static inline void set64(volatile u8 *part, u32 which, u64 value){
	set(part, which, (u32)value);
	set(part, which + 4, (u32)(value >> 32));
}

u64 now(void); // (in 100ths of a second)
#define SECOND 100

// ---- memory.c (these have a lock of their own) ----
bool memory_get(struct memory *m, size_t size); // (it's all 0s)
void memory_free(struct memory *m);

// ---- controller.c ----
bool controller_start(struct controller *c); // (base, size and irq are set)
// Everything after this is for whoever has the controller's lock

// ---- ring.c ----
bool ring_make(struct ring *r); // for something that we tell the controller
void ring_add(struct ring *r, u64 parameter, u32 status, u32 control);
u64 ring_where(const struct ring *r); // where the controller should start, and TRB_CYCLE
// Do a command, and wait for it. (Only the worker does this. The lock's let go while it waits.) Returns the code
u32 command(struct controller *c, u64 parameter, u32 status, u32 control);
void handle_events(struct controller *c);
void wake(struct controller *c);
// Let go of the lock until something's happened, or this much time has gone
void wait_for(struct controller *c, u32 ms);
void wait_a_while(struct controller *c, u32 ms); // (not if there's something to do already)

// ---- transfer.c ----
bool endpoint_make(struct endpoint *e, u8 number, u8 address, u32 max);
void endpoint_free(struct endpoint *e);
// Start one. If it's not usb_ok, there won't be an answer. from is 0 for one of ours
usb_status transfer_start(struct device *d, struct endpoint *e, cap_id from, const usb_transfer *t, const void *data);
void transfer_event(struct controller *c, const struct trb *event);
// It's finished, however that went: tell whoever asked
void transfer_over(struct endpoint *e, usb_status status);
// Nobody wants what this endpoint's doing. (The worker stops it)
// (when it hasn't been started)
void transfer_refuse(cap_id from, u32 tag, usb_status status);
void transfer_drop(struct endpoint *e);
// For the worker: make one that stopped work again, or stop it. Those that have taken too long are found first
void transfers_look_after(struct device *d);
bool transfers_have_ends(const struct controller *c);
// Do one on endpoint 0, and wait. (Only for the worker)
usb_status control(struct device *d, u8 request_type, u8 request, u16 value, u16 index, void *data, u32 *length);

// ---- device.c ----
// Something's been plugged in here, and it's been reset. false: it didn't work, so that could be tried again
bool device_add(struct controller *c, struct device *parent, u32 port, u32 speed);
// It's been unplugged, and so has whatever it's a hub for
void device_remove(struct device *d);
struct device *device_at(const struct controller *c, const struct device *parent, u32 port);
bool endpoint_again(struct device *d, struct endpoint *e); // forget what it was doing. (It's not doing anything now)
bool device_is_hub(struct device *d); // tell the controller
u32 *device_input(const struct device *d, u32 which); // a context: 0's for what changes, 1 is the slot, and then endpoints
void interfaces_look_after(struct device *d); // (those whose driver has ended)

// ---- hub.c ----
bool hub_start(struct device *d);
void hub_look(struct device *d);
void root_look(struct controller *c);

// ---- main.c ----
void bus_answer(const devmgr_bus_get_info *info);

#endif
