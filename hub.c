//              ---- hub.c ----
// this source code (making up part of the xhci driver)
// is copyright 2008 ScottNZ LTD, ALL RIGHTS RESERVED
// this code is covered by the BGL (BFOS Global License)

// Ports: the controller's own, and those of hubs. Has something been plugged in, or unplugged ?

#include "stdlib.h"

#include "xhci.h"

#define SETTLE_TIME 100 // ms, from when something's plugged in until it's really there
#define RESET_TIME 800

// ---- Hubs ----
#define HUB_DESCRIPTOR 0x29
#define SUPER_HUB_DESCRIPTOR 0x2A
#define HUB_THINK_TIME(low) ((low) >> 5 & 3)
#define HUB_SET_DEPTH 12
#define PORT_STATUS_CONNECTED 0x1
#define PORT_STATUS_ENABLED 0x2
#define PORT_STATUS_LOW 0x200
#define PORT_STATUS_HIGH 0x400
#define FEATURE_RESET 4
#define FEATURE_POWER 8
// What's changed (in the top half of the status), and the features that clear each
#define CHANGED_CONNECTION 0x1
#define CHANGED_RESET 0x10
static const u8 clear_features[] = { 16, 17, 18, 19, 20 };
static const u8 super_clear_features[] = { 16, 0, 0, 19, 20, 29, 25, 26 };

#define FROM_PORT (USB_IN | USB_CLASS | USB_TO_OTHER)
#define TO_PORT (USB_CLASS | USB_TO_OTHER)
#define FROM_HUB (USB_IN | USB_CLASS | USB_TO_DEVICE)
#define TO_HUB (USB_CLASS | USB_TO_DEVICE)

static struct endpoint *changes_endpoint(struct device *d){
	const usb_about *about = &d->interfaces[0].about;
	return (about->endpoints > 0) ? &d->endpoints[ENDPOINT_NUMBER(about->endpoint[0].address)] : NULL;
}

// It says when something changes
static void listen(struct device *d){
	struct endpoint *e = changes_endpoint(d);
	const usb_transfer t = { .endpoint = e->address, .length = d->hub->ports / 8 + 1 };
	d->hub->failed = (transfer_start(d, e, (cap_id){ 0 }, &t, NULL) != usb_ok);
}

bool hub_start(struct device *d){
	const bool is_super = (d->speed >= usb_super);
	u8 about[16];
	u32 length = sizeof(about);
	if(changes_endpoint(d) == NULL
			|| control(d, FROM_HUB, USB_GET_DESCRIPTOR, (is_super ? SUPER_HUB_DESCRIPTOR : HUB_DESCRIPTOR) << 8, 0, about, &length) != usb_ok
			|| length < 7 || (d->hub = calloc(1, sizeof(struct hub))) == NULL){
		return false;
	}
	d->hub->ports = (about[2] < MAX_HUB_PORTS) ? about[2] : MAX_HUB_PORTS;
	d->hub->think = HUB_THINK_TIME(about[3]);
	d->hub->is_super = is_super;
	if(is_super && control(d, TO_HUB, HUB_SET_DEPTH, d->depth, 0, NULL, NULL) != usb_ok){
		return false;
	}
	if(!device_is_hub(d)){
		return false;
	}
	for(u32 port = 1; port <= d->hub->ports; port++){
		control(d, TO_PORT, USB_SET_FEATURE, FEATURE_POWER, port, NULL, NULL);
	}
	printf("XHCI: it's a hub, with %u ports\n", (unsigned)d->hub->ports);
	wait_for(d->controller, about[5] * 2 + SETTLE_TIME); // (until they have power)
	d->hub->changed = (2u << d->hub->ports) - 2; // (so they're all looked at)
	listen(d);
	wake(d->controller);
	return true;
}

static bool port_status(struct device *d, u32 port, u32 *status){
	u8 data[4];
	u32 length = sizeof(data);
	if(control(d, FROM_PORT, USB_GET_STATUS, 0, port, data, &length) != usb_ok || length != sizeof(data)){
		return false;
	}
	*status = data[0] | data[1] << 8 | data[2] << 16 | (u32)data[3] << 24;
	return true;
}

static void clear_changes(struct device *d, u32 port, u32 changed){
	const u8 *features = d->hub->is_super ? super_clear_features : clear_features;
	const u32 count = d->hub->is_super ? sizeof(super_clear_features) : sizeof(clear_features);
	for(u32 i = 0; i < count; i++){
		if((changed & (1u << i)) && features[i] != 0){
			control(d, TO_PORT, USB_CLEAR_FEATURE, features[i], port, NULL, NULL);
		}
	}
}

// Returns its speed (0: it didn't work)
static u32 reset_hub_port(struct device *d, u32 port){
	const u64 end = now() + RESET_TIME / 10;
	u32 status = 0;
	if(control(d, TO_PORT, USB_SET_FEATURE, FEATURE_RESET, port, NULL, NULL) != usb_ok){
		return 0;
	}
	do{
		wait_for(d->controller, 20);
		if(!port_status(d, port, &status) || now() > end){
			return 0;
		}
	}while(!(status >> 16 & CHANGED_RESET));
	clear_changes(d, port, status >> 16);
	if(!(status & PORT_STATUS_ENABLED)){
		return 0;
	}
	return d->hub->is_super ? usb_super : (status & PORT_STATUS_LOW) ? usb_low : (status & PORT_STATUS_HIGH) ? usb_high : usb_full;
}

static void look_at_hub_port(struct device *d, u32 port){
	struct controller *c = d->controller;
	struct device *there = device_at(c, d, port);
	u32 status;
	if(!port_status(d, port, &status)){
		return;
	}
	clear_changes(d, port, status >> 16);
	if(there != NULL && (!(status & PORT_STATUS_CONNECTED) || (status >> 16 & CHANGED_CONNECTION))){
		device_remove(there);
		there = NULL;
	}
	if(there != NULL || !(status & PORT_STATUS_CONNECTED)){
		return;
	}
	wait_for(c, SETTLE_TIME);
	for(int tries = 0; tries < TRIES; tries++){
		const u32 speed = reset_hub_port(d, port);
		if(speed != 0 && device_add(c, d, port, speed)){
			return;
		}
		if(!port_status(d, port, &status) || !(status & PORT_STATUS_CONNECTED)){
			return; // (it's gone)
		}
	}
	printf("XHCI: a hub's port %u doesn't work\n", (unsigned)port);
}

void hub_look(struct device *d){
	struct hub *h = d->hub;
	struct endpoint *e = changes_endpoint(d);
	if(e->done && !h->failed){
		e->done = false;
		if(e->result == usb_ok){
			const u8 *data = (const u8 *)e->buffer.at + sizeof(usb_answer);
			for(u32 i = 0; i < e->length - e->missing && i < sizeof(h->changed); i++){
				h->changed |= (u32)data[i] << (i * 8);
			}
		}
		listen(d);
	}
	for(u32 port = 1; port <= h->ports; port++){
		if(h->changed & (1u << port)){
			h->changed &= ~(1u << port);
			look_at_hub_port(d, port);
		}
	}
	h->changed = 0; // (0 is its own power)
}

// ---- The controller's ----
static u32 port_get(const struct controller *c, u32 port){
	return get(c->operational, OP_PORT(port));
}

static void port_set(const struct controller *c, u32 port, u32 bits){
	set(c->operational, OP_PORT(port), (port_get(c, port) & PORT_KEEP) | bits);
}

// Returns its speed (0: it didn't work)
static u32 reset_port(struct controller *c, u32 port, bool again){
	const bool is_super = c->super_ports & (1u << port);
	const u64 end = now() + RESET_TIME / 10;
	const u32 link = PORT_LINK(port_get(c, port));
	// (the fast ones have done it already, unless something's wrong)
	if(!is_super || again || link == LINK_INACTIVE || link == LINK_COMPLIANCE){
		port_set(c, port, is_super ? PORT_WARM_RESET : PORT_RESET);
	}
	u32 status;
	do{
		wait_for(c, 20);
		status = port_get(c, port);
		if(now() > end || !(status & PORT_CONNECTED)){
			return 0;
		}
	}while((status & PORT_RESET) || !(status & PORT_ENABLED));
	port_set(c, port, status & PORT_CHANGES);
	wait_for(c, 20); // (it doesn't have to answer for the first 10 ms)
	return PORT_SPEED(status);
}

static void look_at_port(struct controller *c, u32 port){
	struct device *there = device_at(c, NULL, port);
	const u32 status = port_get(c, port);
	port_set(c, port, status & PORT_CHANGES);
	if(there != NULL && (!(status & PORT_CONNECTED) || (status & PORT_CONNECT_CHANGED))){
		device_remove(there);
		there = NULL;
	}
	if(there != NULL || !(status & PORT_CONNECTED)){
		return;
	}
	wait_for(c, SETTLE_TIME);
	for(int tries = 0; tries < TRIES; tries++){
		const u32 speed = reset_port(c, port, tries > 0);
		if(speed != 0 && device_add(c, NULL, port, speed)){
			return;
		}
		if(!(port_get(c, port) & PORT_CONNECTED)){
			return; // (it's gone)
		}
	}
	printf("XHCI: controller %u's port %u doesn't work\n", (unsigned)c->number, (unsigned)port);
}

void root_look(struct controller *c){
	for(u32 port = 1; port <= c->ports; port++){
		if(c->ports_changed & (1u << port)){
			c->ports_changed &= ~(1u << port);
			look_at_port(c, port);
		}
	}
	c->ports_changed = 0;
}
