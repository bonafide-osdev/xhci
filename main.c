//              ---- main.c ----
// this source code (making up part of the xhci driver)
// is copyright 2008 ScottNZ LTD, ALL RIGHTS RESERVED
// this code is covered by the BGL (BFOS Global License)

// USB, on controllers that have xHCI (which is all of the newer ones). This is the bus's driver: it finds devices, and
// tells devmgr. Hubs are its own. The other devices have drivers, which it does transfers for (see usb/usb.h)

#include "stdlib.h"

#include "xhci.h"

#define PCI_BAR1 0x14 // (the top half of where its registers are)

// Any of the packets that devmgr or a device's driver sends
union packet {
	devmgr_packet header; // (USB's is the same)
	devmgr_driver_find_device found;
	devmgr_device_get_info info;
	devmgr_bus_add_device added;
	devmgr_bus_get_info asked;
	devmgr_bus_connect connect;
	usb_transfer transfer;
	char data[sizeof(usb_transfer) + USB_DATA_MAX];
};

struct controller *controllers = NULL;
devmgr_bus_ids bus;

void bus_answer(const devmgr_bus_get_info *info){
	devmgr_bus_get_info answer = *info;
	if(!ipc_reply(devmgr_get_cap(), &answer, sizeof(answer), NULL, 0)){
		printf("XHCI: FAILURE answering devmgr\n");
	}
}

// ---- Finding controllers ----
static void controller_found(u32 id){
	static u32 count = 0;
	struct controller *c = calloc(1, sizeof(struct controller));
	if(c == NULL || count == MAX_CONTROLLERS){
		printf("XHCI: can't have another controller\n");
		free(c);
		return;
	}
	c->device = id;
	c->number = count++;
	c->next = controllers;
	controllers = c;
	if(!devmgr_dev_get_info(id, devmgr_mem, 0) || !devmgr_dev_get_info(id, devmgr_cust, PCI_BAR1) || !devmgr_dev_get_info(id, devmgr_irq, DEVMGR_IRQ_MESSAGE)){
		printf("XHCI: couldn't ask devmgr about a controller\n");
		c->failed = true;
	}
}

static void got_info(const devmgr_device_get_info *ddgi){
	struct controller *c = controllers;
	while(c != NULL && c->device != ddgi->Did){
		c = c->next;
	}
	if(c == NULL || c->ready || c->failed){
		return;
	}
	const u64 value = ddgi->info.start;
	switch(ddgi->dit){
		case devmgr_mem:
			c->base = value;
			c->size = ddgi->info.length;
			break;
		case devmgr_cust:
			c->is_high = (value != 0);
			break;
		case devmgr_irq:
			c->irq = value;
			if(c->base == 0 || c->size < PAGE || c->is_high || value == 0){
				printf("XHCI: can't use controller %u (registers at 0x%x%s, IRQ %u)\n", (unsigned)c->number,
					(unsigned)c->base, c->is_high ? " and above 4 GB" : "", (unsigned)value);
				c->failed = true;
			}else{
				c->failed = !controller_start(c);
			}
			break;
		default:
			break;
	}
}

// ---- Devices ----
// Do something with the interface that has this id (or, if that's 0, this driver). It has the lock then. false: there
// isn't one
typedef void (*interface_func)(struct device *d, struct interface *in, void *param);
static bool with_interface(u32 id, cap_id driver, interface_func func, void *param){
	bool found = false;
	for(struct controller *c = controllers; c != NULL && !found; c = c->next){
		if(!c->ready){
			continue;
		}
		pthread_mutex_lock(&c->lock);
		for(u32 slot = 1; slot <= MAX_SLOTS && !found; slot++){
			struct device *d = c->devices[slot];
			for(u32 i = 0; d != NULL && !d->gone && i < MAX_INTERFACES && !found; i++){
				struct interface *in = &d->interfaces[i];
				if(in->told && ((id != 0) ? in->id == id : in->driver.id == driver.id)){
					func(d, in, param);
					found = true;
				}
			}
		}
		pthread_mutex_unlock(&c->lock);
	}
	return found;
}

static void driver_over(struct device *d, struct interface *in, void *param){
	if(param != NULL){
		in->asked = *(const devmgr_bus_get_info *)param;
	}
	in->off = true;
	wake(d->controller);
}

// devmgr wants to know something about a device
static void get_info(struct device *d, struct interface *in, void *param){
	devmgr_bus_get_info *dbgi = param;
	devmgr_bus_get_info_part info = { 0, 0, 0 };
	switch(dbgi->dit){
		case devmgr_vendev:
			info.start = in->about.vendor;
			info.length = in->about.product;
			break;
		case devmgr_class:
			info.start = DEVMGR_CLASS(in->about.class, in->about.subclass, in->about.protocol);
			break;
		case devmgr_off:
			driver_over(d, in, dbgi); // (the answer's when it's stopped)
			return;
		default:
			break; // (it doesn't have any of the others)
	}
	dbgi->info = info;
	bus_answer(dbgi);
}

static void connect(struct device *d, struct interface *in, void *param){
	const cap_id cap = ((const devmgr_bus_connect *)param)->cap;
	if(in->driver.id != 0){ // (it's asked again)
		cap_destroy(in->driver);
	}
	(void)d;
	in->driver = cap;
}

static void answer_about(struct device *d, struct interface *in, void *param){
	(void)d;
	(void)param;
	usb_about about = in->about;
	ipc_reply(in->driver, &about, sizeof(about), NULL, 0); // (it could have gone)
}

static struct endpoint *find_endpoint(struct device *d, const struct interface *in, u8 address){
	if(address == 0){
		return &d->endpoints[CONTROL_ENDPOINT_NUMBER];
	}
	for(u32 i = 0; i < in->about.endpoints; i++){
		if(in->about.endpoint[i].address == address){
			return &d->endpoints[ENDPOINT_NUMBER(address)];
		}
	}
	return NULL;
}

// Is this for one of its endpoints to start again ? The controller has to do that at the same time
static bool is_clear(const usb_transfer *t){
	return t->endpoint == 0 && t->request_type == USB_TO_ENDPOINT && t->request == USB_CLEAR_FEATURE && t->value == 0 && t->length == 0;
}

static void transfer(struct device *d, struct interface *in, void *param){
	const usb_transfer *t = param;
	const bool to_device = !(((t->endpoint == 0) ? t->request_type : t->endpoint) & USB_IN);
	struct endpoint *e = find_endpoint(d, in, t->endpoint);
	usb_status status = usb_bad;
	if(is_clear(t) && (e = find_endpoint(d, in, t->index)) != NULL && t->index != 0){
		if(e->state != endpoint_ready || e->clear_from.id != 0){
			transfer_refuse(in->driver, t->tag, usb_busy);
			return;
		}
		e->clear_from = in->driver;
		e->clear_tag = t->tag;
		wake(d->controller);
		return;
	}
	if(e != NULL && t->header.data_length == sizeof(*t) - sizeof(usb_packet) + (to_device ? t->length : 0)){
		status = transfer_start(d, e, in->driver, t, t->data);
	}
	if(status != usb_ok){
		transfer_refuse(in->driver, t->tag, status);
	}else if(t->time != 0){
		wake(d->controller); // (so it knows that this can take too long)
	}
}

// ---- Messages ----
static void from_devmgr(union packet *p, size_t size){
	const u32 type = p->header.type;
	if(size == sizeof(p->found) && type == DEVMGR_DRIVER_FIND_DEVICE){
		controller_found(p->found.Did);
	}else if(size == sizeof(p->info) && type == DEVMGR_DEVICE_GET_INFO){
		got_info(&p->info);
	}else if(size == sizeof(p->added) && type == DEVMGR_BUS_ADD_DEVICE){
		// (it has our ids, so we don't need its)
	}else if(size == sizeof(p->asked) && type == DEVMGR_BUS_GET_INFO){
		if(!with_interface(p->asked.Did, (cap_id){ 0 }, get_info, &p->asked)){
			p->asked.info = (devmgr_bus_get_info_part){ 0, 0, 0 };
			bus_answer(&p->asked); // (it's just gone)
		}
	}else if(size == sizeof(p->connect) && type == DEVMGR_BUS_CONNECT){
		if(!with_interface(p->connect.Did, (cap_id){ 0 }, connect, &p->connect)){
			cap_destroy(p->connect.cap);
		}
	}else{
		printf("XHCI: not handling 0x%x atm\n", (unsigned)type);
	}
}

static void from_driver(cap_id from, union packet *p, size_t size){
	const u32 type = p->header.type;
	const bool about = (size == sizeof(p->header) && type == USB_ABOUT);
	const bool is_transfer = (size >= sizeof(p->transfer) && type == USB_TRANSFER && p->header.data_length == size - sizeof(usb_packet));
	if(!about && !is_transfer){
		printf("XHCI: not handling 0x%x atm\n", (unsigned)type);
	}else if(!with_interface(0, from, about ? answer_about : transfer, p) && is_transfer){
		transfer_refuse(from, p->transfer.tag, usb_gone);
	}
}

int main(void){
	if(!devmgr_driv_init("XHCI", "USB", "BUS") || !devmgr_bus_make("USB", 0, &bus)
			|| !devmgr_driv_find_class("PCI", DEVMGR_CLASS(0xC, 3, 0x30), DEVMGR_CLASS_ALL)){
		printf("XHCI: FAILURE telling devmgr about us\n");
		return 1;
	}
	printf("XHCI: started\n");
	while(1){
		static union packet p;
		cap_id from = { CAP_ALL };
		const size_t size = ipc_recv(&from, &p, sizeof(p), NULL, 0, true);
		if(size >= sizeof(p.header) && from.id == devmgr_get_cap().id){
			from_devmgr(&p, size);
		}else if(size >= sizeof(p.header)){
			from_driver(from, &p, size);
		}else if(size == 0 && from.id != CAP_ALL && from.id != devmgr_get_cap().id){
			with_interface(0, from, driver_over, NULL);
		}else{
			yield(); // (NPM's doesn't wait)
		}
	}
}
