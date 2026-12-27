//              ---- device.c ----
// this source code (making up part of the xhci driver)
// is copyright 2008 ScottNZ LTD, ALL RIGHTS RESERVED
// this code is covered by the BGL (BFOS Global License)

// Finding out what a device is, and telling the controller and devmgr

#include "stdlib.h"
#include "string.h"

#include "xhci.h"

#define DESCRIPTORS_MAX 4096
#define SUPER_COMPANION 0x30 // (a descriptor after each endpoint's: how many packets it can send together)

// Our ids (for devmgr) say where a device is, so it has the same one if we're started again
#define DEVICE_ID(controller, root_port, route, interface) \
	((route) | (root_port) << 20 | (controller) << 25 | (u32)(interface) << 28)

// ---- Contexts ----
static u32 *context_in(const struct controller *c, const struct memory *m, u32 which){
	return (u32 *)((u8 *)m->at + which * c->context_size);
}

u32 *device_input(const struct device *d, u32 which){
	return context_in(d->controller, &d->input, which);
}

// The controller only looks at the ones that we say have changed
static void changes(const struct device *d, u32 bits){
	device_input(d, 0)[0] = 0; // (none are taken away)
	device_input(d, 0)[1] = bits;
}

static void endpoint_context(const struct device *d, const struct endpoint *e){
	const u64 where = ring_where(&e->ring);
	const u32 most = e->packet * (e->burst + 1);
	const bool periodic = ((e->type & 3) == usb_interrupt);
	u32 *context = device_input(d, e->number + 1);
	context[0] = ENDPOINT0_INTERVAL(e->interval);
	context[1] = ENDPOINT1_TYPE(e->type) | ENDPOINT1_ERRORS | ENDPOINT1_BURST(e->burst) | ENDPOINT1_PACKET(e->packet);
	context[2] = (u32)where;
	context[3] = (u32)(where >> 32);
	context[4] = ENDPOINT4_AVERAGE(periodic ? most : (e->type == CONTROL_ENDPOINT) ? 8 : 1024) | (periodic ? ENDPOINT4_INTERVAL_MAX(most) : 0);
}

static void slot_context(const struct device *d){
	u32 *context = device_input(d, 1);
	context[0] = SLOT0_ROUTE(d->route) | SLOT0_SPEED(d->speed) | SLOT0_LAST(d->last) | ((d->hub != NULL) ? SLOT0_HUB : 0);
	context[1] = SLOT1_ROOT_PORT(d->root_port) | ((d->hub != NULL) ? SLOT1_PORTS(d->hub->ports) : 0);
	context[2] = 0;
	if(d->speed == usb_full || d->speed == usb_low){
		// (the last fast hub before it talks to it, for the controller)
		const struct device *from = d;
		while(from->parent != NULL && from->parent->speed != usb_high){
			from = from->parent;
		}
		if(from->parent != NULL){
			context[2] = SLOT2_TT(from->parent->slot, from->port);
		}
	}else if(d->hub != NULL && d->speed == usb_high){
		context[2] = SLOT2_THINK(d->hub->think);
	}
}

// ---- What it says that it is ----
static usb_status get_descriptor(struct device *d, u8 type, u8 *data, u32 length, u32 *got){
	*got = length;
	return control(d, USB_IN | USB_STANDARD | USB_TO_DEVICE, USB_GET_DESCRIPTOR, type << 8, 0, data, got);
}

static u32 first_packet(u32 speed){
	return (speed >= usb_super) ? 512 : (speed == usb_high) ? 64 : 8;
}

// A full speed device's first packets can be bigger than 8, but only it knows
static bool fix_packet(struct device *d, u32 packet){
	if(d->speed != usb_full || packet == first_packet(d->speed)){
		return true;
	}
	if(packet != 16 && packet != 32 && packet != 64){
		return false;
	}
	changes(d, 2);
	d->endpoints[CONTROL_ENDPOINT_NUMBER].packet = packet;
	endpoint_context(d, &d->endpoints[CONTROL_ENDPOINT_NUMBER]);
	return command(d->controller, d->input.physical, 0, TRB_TYPE(TRB_EVALUATE) | TRB_SLOT(d->slot)) == CODE_SUCCESS;
}

// How often it should be asked: 2 to the power of this, in 125 us
static u32 interval_of(const struct device *d, u32 interval){
	if(d->speed >= usb_high){
		return (interval < 1) ? 0 : (interval > 16) ? 15 : interval - 1;
	}
	u32 power = 3; // (that's 1 ms, which is what theirs is in)
	while(power < 10 && (2u << (power - 3)) <= interval){
		power++;
	}
	return power;
}

static bool add_endpoint(struct device *d, struct interface *i, const u8 *descriptor, u32 burst){
	const u8 address = descriptor[2] & 0x8F, number = ENDPOINT_NUMBER(address);
	const u32 type = descriptor[3] & 3, size = descriptor[4] | descriptor[5] << 8, packet = size & 0x7FF;
	if((type != usb_bulk && type != usb_interrupt) || i->about.endpoints == USB_ENDPOINTS || (address & 0xF) == 0
			|| packet == 0 || d->endpoints[number].exists){
		return true; // (we can't use it, but the rest could be fine)
	}
	if(d->speed == usb_high && type == usb_interrupt){
		burst = size >> 11 & 3;
	}
	struct endpoint *e = &d->endpoints[number];
	if(!endpoint_make(e, number, address, (type == usb_bulk) ? USB_DATA_MAX : PAGE - sizeof(usb_answer))){
		return false;
	}
	e->type = type + ((address & USB_IN) ? 4 : 0);
	e->packet = packet;
	e->burst = burst;
	e->interval = (type == usb_interrupt) ? interval_of(d, descriptor[6]) : 0;
	endpoint_context(d, e);
	d->last = (number > d->last) ? number : d->last;
	i->about.endpoint[i->about.endpoints++] = (usb_endpoint){ .address = address, .type = type, .packet = packet };
	return true;
}

// What's in its configuration ?
static bool look_at_configuration(struct device *d, const u8 *data, u32 length, const usb_about *about){
	struct interface *i = NULL;
	u32 count = 0;
	for(u32 at = 0; at + 2 <= length; at += data[at]){
		const u8 *descriptor = &data[at];
		if(descriptor[0] < 2 || at + descriptor[0] > length){
			printf("XHCI: a device's descriptors don't make sense\n");
			return false;
		}
		if(descriptor[1] == USB_DESCRIPTOR_INTERFACE && descriptor[0] >= 9){
			i = NULL;
			if(descriptor[3] == 0 && count < MAX_INTERFACES){ // (we don't use the alternatives)
				i = &d->interfaces[count++];
				i->about = *about;
				i->about.number = descriptor[2];
				i->about.class = descriptor[5];
				i->about.subclass = descriptor[6];
				i->about.protocol = descriptor[7];
			}
		}else if(descriptor[1] == USB_DESCRIPTOR_ENDPOINT && descriptor[0] >= 7 && i != NULL){
			const u8 *next = descriptor + descriptor[0];
			const bool has_more = (at + descriptor[0] + 3 <= length && next[1] == SUPER_COMPANION && d->speed >= usb_super);
			if(!add_endpoint(d, i, descriptor, has_more ? next[2] & 0xF : 0)){
				return false;
			}
		}
	}
	return count > 0;
}

static bool configure(struct device *d, const usb_about *about, u8 *data){
	u32 length;
	if(get_descriptor(d, USB_DESCRIPTOR_CONFIGURATION, data, 9, &length) != usb_ok || length < 9){
		return false;
	}
	const u32 total = data[2] | data[3] << 8;
	if(get_descriptor(d, USB_DESCRIPTOR_CONFIGURATION, data, (total < DESCRIPTORS_MAX) ? total : DESCRIPTORS_MAX, &length) != usb_ok
			|| length < 9 || !look_at_configuration(d, data, length, about)){
		return false;
	}
	const u8 configuration = data[5];
	u32 bits = 1;
	for(u32 i = CONTROL_ENDPOINT_NUMBER + 1; i <= d->last; i++){
		bits |= d->endpoints[i].exists ? 1u << i : 0;
	}
	changes(d, bits);
	slot_context(d);
	const u32 code = command(d->controller, d->input.physical, 0, TRB_TYPE(TRB_CONFIGURE) | TRB_SLOT(d->slot));
	if(code != CODE_SUCCESS){
		printf("XHCI: the controller can't use a device's endpoints (%u)\n", (unsigned)code);
		return false;
	}
	return control(d, USB_STANDARD | USB_TO_DEVICE, USB_SET_CONFIGURATION, configuration, 0, NULL, NULL) == usb_ok;
}

bool endpoint_again(struct device *d, struct endpoint *e){
	changes(d, 1 | 1u << e->number);
	device_input(d, 0)[0] = 1u << e->number; // (it's taken away, and then it's a new one)
	slot_context(d);
	endpoint_context(d, e);
	return command(d->controller, d->input.physical, 0, TRB_TYPE(TRB_CONFIGURE) | TRB_SLOT(d->slot)) == CODE_SUCCESS;
}

bool device_is_hub(struct device *d){
	changes(d, 1);
	slot_context(d);
	return command(d->controller, d->input.physical, 0, TRB_TYPE(TRB_CONFIGURE) | TRB_SLOT(d->slot)) == CODE_SUCCESS;
}

static void tell_devmgr(struct device *d){
	for(u32 i = 0; i < MAX_INTERFACES; i++){
		struct interface *in = &d->interfaces[i];
		if(in->about.speed == 0){
			continue; // (there isn't one)
		}
		in->id = DEVICE_ID(d->controller->number, d->root_port, d->route, i);
		in->told = devmgr_bus_new_device(&bus, in->id, DEVICE_CONNECTED | DEVICE_ACTIVE);
	}
}

static bool find_out(struct device *d){
	struct controller *c = d->controller;
	u8 *data = malloc(DESCRIPTORS_MAX);
	u32 length;
	bool ok = false;
	if(data == NULL){
		return false;
	}
	if(get_descriptor(d, USB_DESCRIPTOR_DEVICE, data, 8, &length) == usb_ok && length == 8 && fix_packet(d, data[7])
			&& get_descriptor(d, USB_DESCRIPTOR_DEVICE, data, 18, &length) == usb_ok && length == 18){
		const u8 class = data[4];
		const usb_about about = {
			.header = { USB_ABOUT, sizeof(about) - sizeof(usb_packet) },
			.vendor = data[8] | data[9] << 8,
			.product = data[10] | data[11] << 8,
			.version = data[12] | data[13] << 8,
			.speed = d->speed,
		};
		ok = configure(d, &about, data);
		if(ok){
			printf("XHCI: controller %u's port %u (route 0x%x) has %x from %x, speed %u, class %u\n", (unsigned)c->number,
				(unsigned)d->root_port, (unsigned)d->route, about.product, about.vendor, (unsigned)d->speed, d->interfaces[0].about.class);
			if(class == USB_CLASS_HUB || d->interfaces[0].about.class == USB_CLASS_HUB){
				ok = hub_start(d);
			}else{
				tell_devmgr(d);
			}
		}
	}
	free(data);
	return ok;
}

static bool address(struct device *d){
	struct controller *c = d->controller;
	struct endpoint *e = &d->endpoints[CONTROL_ENDPOINT_NUMBER];
	if(!memory_get(&d->contexts, PAGE) || !memory_get(&d->input, PAGE) || !endpoint_make(e, CONTROL_ENDPOINT_NUMBER, 0, USB_DATA_MAX)){
		return false;
	}
	slot_context(d);
	e->type = CONTROL_ENDPOINT;
	e->packet = first_packet(d->speed);
	endpoint_context(d, e);
	changes(d, 3);
	((volatile u64 *)c->contexts.at)[d->slot] = d->contexts.physical;
	const u32 code = command(c, d->input.physical, 0, TRB_TYPE(TRB_ADDRESS_DEVICE) | TRB_SLOT(d->slot));
	if(code != CODE_SUCCESS){
		printf("XHCI: a device didn't take its address (%u)\n", (unsigned)code);
		return false;
	}
	wait_for(c, 10); // (it can take a moment to use it)
	return true;
}

bool device_add(struct controller *c, struct device *parent, u32 port, u32 speed){
	const u32 depth = (parent != NULL) ? parent->depth + 1 : 0;
	if(depth > MAX_DEPTH || (parent != NULL && port > MAX_HUB_PORTS)){
		printf("XHCI: there are too many hubs\n");
		return true; // (trying again won't help)
	}
	const u32 code = command(c, 0, 0, TRB_TYPE(TRB_ENABLE_SLOT)), slot = c->command_slot;
	if(code != CODE_SUCCESS || slot == 0 || slot > MAX_SLOTS){
		printf("XHCI: there are too many devices (%u)\n", (unsigned)code);
		return true;
	}
	struct device *d = calloc(1, sizeof(struct device));
	if(d == NULL){
		command(c, 0, 0, TRB_TYPE(TRB_DISABLE_SLOT) | TRB_SLOT(slot));
		return true;
	}
	*d = (struct device){ .controller = c, .parent = parent, .port = port, .slot = slot, .speed = speed, .depth = depth,
		.last = CONTROL_ENDPOINT_NUMBER, .root_port = port };
	if(parent != NULL){
		d->root_port = parent->root_port;
		d->route = parent->route | port << (4 * parent->depth);
	}
	c->devices[slot] = d;
	if(address(d) && find_out(d)){
		return true;
	}
	printf("XHCI: controller %u's port %u (route 0x%x) has something that doesn't work\n", (unsigned)c->number,
		(unsigned)d->root_port, (unsigned)d->route);
	device_remove(d);
	return false;
}

struct device *device_at(const struct controller *c, const struct device *parent, u32 port){
	for(u32 slot = 1; slot <= MAX_SLOTS; slot++){
		struct device *d = c->devices[slot];
		if(d != NULL && d->parent == parent && d->port == port){
			return d;
		}
	}
	return NULL;
}

static void close_driver(struct interface *in){
	if(in->driver.id != 0){
		cap_destroy(in->driver);
	}
	in->driver.id = 0;
	in->off = false;
	if(in->asked.header.type != 0){
		bus_answer(&in->asked);
	}
	in->asked.header.type = 0;
}

void device_remove(struct device *d){
	struct controller *c = d->controller;
	d->gone = true;
	for(u32 slot = 1; slot <= MAX_SLOTS; slot++){
		if(c->devices[slot] != NULL && c->devices[slot]->parent == d){
			device_remove(c->devices[slot]);
		}
	}
	command(c, 0, 0, TRB_TYPE(TRB_DISABLE_SLOT) | TRB_SLOT(d->slot)); // (it can't use its memory after this)
	for(u32 i = CONTROL_ENDPOINT_NUMBER; i <= d->last; i++){
		if(d->endpoints[i].clear_from.id != 0){
			transfer_refuse(d->endpoints[i].clear_from, d->endpoints[i].clear_tag, usb_gone);
		}
		if(d->endpoints[i].exists && d->endpoints[i].state != endpoint_ready){
			transfer_over(&d->endpoints[i], usb_gone);
		}
	}
	for(u32 i = 0; i < MAX_INTERFACES; i++){
		struct interface *in = &d->interfaces[i];
		if(in->told){
			devmgr_bus_device_gone(&bus, in->id);
		}
		close_driver(in);
	}
	c->devices[d->slot] = NULL;
	((volatile u64 *)c->contexts.at)[d->slot] = 0;
	for(u32 i = CONTROL_ENDPOINT_NUMBER; i <= d->last; i++){
		endpoint_free(&d->endpoints[i]);
	}
	memory_free(&d->contexts);
	memory_free(&d->input);
	free(d->hub);
	free(d);
}

// It's stopped once none of its endpoints has a transfer, and nor does endpoint 0 (from it)
static bool stop(struct device *d, const struct interface *in){
	bool stopped = true;
	for(u32 i = CONTROL_ENDPOINT_NUMBER; i <= d->last; i++){
		struct endpoint *e = &d->endpoints[i];
		bool ours = (i == CONTROL_ENDPOINT_NUMBER && e->from.id == in->driver.id);
		for(u32 k = 0; k < in->about.endpoints; k++){
			ours = ours || e->address == in->about.endpoint[k].address;
		}
		if(e->exists && ours && e->state != endpoint_ready){
			stopped = false;
			transfer_drop(e);
		}
		if(ours){
			e->clear_from.id = 0;
		}
	}
	return stopped;
}

void interfaces_look_after(struct device *d){
	for(u32 i = 0; i < MAX_INTERFACES; i++){
		struct interface *in = &d->interfaces[i];
		if(in->off){
			if(!stop(d, in)){
				transfers_look_after(d);
			}
			close_driver(in);
		}
	}
}
