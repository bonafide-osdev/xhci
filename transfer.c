//              ---- transfer.c ----
// this source code (making up part of the xhci driver)
// is copyright 2008 ScottNZ LTD, ALL RIGHTS RESERVED
// this code is covered by the BGL (BFOS Global License)

// Sending data to a device's endpoints, and getting it from them

#include "string.h"

#include "xhci.h"

#define CONTROL_TIME 5000 // ms (what USB says that a device can take)

static u8 *data_of(const struct endpoint *e){
	return (u8 *)e->buffer.at + sizeof(usb_answer);
}

bool endpoint_make(struct endpoint *e, u8 number, u8 address, u32 max){
	*e = (struct endpoint){ .number = number, .address = address, .max = max };
	e->exists = ring_make(&e->ring) && memory_get(&e->buffer, sizeof(usb_answer) + max);
	if(!e->exists){
		endpoint_free(e);
	}
	return e->exists;
}

void endpoint_free(struct endpoint *e){
	memory_free(&e->ring.memory);
	memory_free(&e->buffer);
	e->exists = false;
}

usb_status transfer_start(struct device *d, struct endpoint *e, cap_id from, const usb_transfer *t, const void *data){
	const u32 physical = e->buffer.physical + sizeof(usb_answer);
	if(d->gone){
		return usb_gone;
	}
	if(!e->exists || t->length > e->max){
		return usb_bad;
	}
	if(e->state != endpoint_ready){
		return usb_busy;
	}
	e->state = endpoint_running;
	e->from = from;
	e->tag = t->tag;
	e->in = ((t->endpoint == 0) ? t->request_type : t->endpoint) & USB_IN;
	e->length = t->length;
	e->missing = 0;
	e->ends = (t->time != 0) ? now() + t->time / 10 + 1 : 0;
	if(from.id == 0){
		e->done = false;
	}
	if(!e->in && t->length > 0){
		memcpy(data_of(e), data, t->length);
	}
	if(t->endpoint == 0){
		const u64 setup = t->request_type | (u32)t->request << 8 | (u32)t->value << 16 | (u64)t->index << 32 | (u64)t->length << 48;
		const bool data_in = (e->in && t->length > 0);
		ring_add(&e->ring, setup, 8, TRB_TYPE(TRB_SETUP) | TRB_IMMEDIATE
			| (t->length == 0 ? SETUP_NO_DATA : e->in ? SETUP_IN : SETUP_OUT));
		if(t->length > 0){
			ring_add(&e->ring, physical, t->length, TRB_TYPE(TRB_DATA) | TRB_SHORT | (e->in ? TRB_IN : 0));
		}
		ring_add(&e->ring, 0, 0, TRB_TYPE(TRB_STATUS) | TRB_TELL | (data_in ? 0 : TRB_IN));
	}else{
		ring_add(&e->ring, physical, t->length, TRB_TYPE(TRB_NORMAL) | TRB_TELL | TRB_SHORT);
	}
	d->controller->doorbells[d->slot] = e->number;
	return usb_ok;
}

void transfer_over(struct endpoint *e, usb_status status){
	const u32 length = (status == usb_ok && e->missing <= e->length) ? e->length - e->missing : 0;
	const size_t size = sizeof(usb_answer) + (e->in ? length : 0);
	usb_answer *answer = e->buffer.at;
	e->state = endpoint_ready;
	*answer = (usb_answer){
		.header = { USB_TRANSFER, size - sizeof(usb_packet) },
		.tag = e->tag,
		.status = status,
		.length = length,
	};
	if(e->from.id != 0){
		ipc_reply(e->from, answer, size, NULL, 0); // (if that doesn't work, we'll hear that it's gone)
	}else{
		e->result = status;
		e->done = true;
	}
}

void transfer_event(struct controller *c, const struct trb *event){
	const u32 slot = EVENT_SLOT(event->control), code = EVENT_CODE(event->status);
	struct device *d = (slot <= MAX_SLOTS) ? c->devices[slot] : NULL;
	struct endpoint *e = (d != NULL) ? &d->endpoints[EVENT_ENDPOINT(event->control)] : NULL;
	if(e == NULL || !e->exists || (e->state != endpoint_running && e->state != endpoint_late)){
		return;
	}
	if(code >= CODE_STOPPED && code <= CODE_STOPPED_SHORT){
		return; // (we did that)
	}
	if(code == CODE_SHORT && e->number == CONTROL_ENDPOINT_NUMBER){
		e->missing = EVENT_LENGTH(event->status); // (there's another, once it's finished)
		return;
	}
	if(code == CODE_SUCCESS || code == CODE_SHORT){
		if(e->number != CONTROL_ENDPOINT_NUMBER){
			e->missing = EVENT_LENGTH(event->status);
		}
		transfer_over(e, usb_ok);
		if(e->from.id == 0){
			wake(c);
		}
		return;
	}
	if(e->state == endpoint_running){
		e->status = (code == CODE_STALL) ? usb_stalled : usb_failed;
	}
	e->state = endpoint_broken;
	wake(c);
}

void transfer_refuse(cap_id from, u32 tag, usb_status status){
	usb_answer answer = {
		.header = { USB_TRANSFER, sizeof(answer) - sizeof(usb_packet) },
		.tag = tag,
		.status = status,
	};
	ipc_reply(from, &answer, sizeof(answer), NULL, 0);
}

void transfer_drop(struct endpoint *e){
	if(e->state == endpoint_running){
		e->state = endpoint_late;
		e->status = usb_gone;
	}
	e->from.id = 0;
}

static u32 endpoint_command(struct device *d, const struct endpoint *e, u32 type){
	const u64 where = (type == TRB_SET_DEQUEUE) ? ring_where(&e->ring) : 0;
	return command(d->controller, where, 0, TRB_TYPE(type) | TRB_SLOT(d->slot) | TRB_ENDPOINT(e->number));
}

static void look_after(struct device *d, struct endpoint *e);

// Tell the device that an endpoint works again. (Its driver could be using endpoint 0)
static usb_status clear_halt(struct device *d, const struct endpoint *e){
	usb_status status = usb_busy;
	for(int tries = 0; tries < 50 && status == usb_busy; tries++){
		status = control(d, USB_TO_ENDPOINT, USB_CLEAR_FEATURE, 0, e->address, NULL, NULL);
		if(status == usb_busy){
			wait_for(d->controller, 20);
			look_after(d, &d->endpoints[CONTROL_ENDPOINT_NUMBER]);
		}
	}
	return status;
}

static void look_after(struct device *d, struct endpoint *e){
	if(e->state == endpoint_running && e->ends != 0 && now() > e->ends){
		e->state = endpoint_late;
		e->status = usb_timed_out;
	}
	if(e->state == endpoint_late){
		endpoint_command(d, e, TRB_STOP_ENDPOINT);
	}
	const bool broken = (e->state == endpoint_broken);
	if(!broken && e->state != endpoint_late){
		return; // (it could have finished by now)
	}
	const usb_status status = e->status;
	if(broken){
		endpoint_command(d, e, TRB_RESET_ENDPOINT);
	}
	endpoint_command(d, e, TRB_SET_DEQUEUE); // (after what it was doing)
	if(broken && e->number != CONTROL_ENDPOINT_NUMBER){
		clear_halt(d, e);
	}
	transfer_over(e, status);
}

// Its driver asked for it to start again, so what each side expects next is the same
static void start_again(struct device *d, struct endpoint *e){
	usb_status status = endpoint_again(d, e) ? usb_ok : usb_failed;
	if(status == usb_ok){
		status = clear_halt(d, e);
	}
	if(e->clear_from.id != 0){
		transfer_refuse(e->clear_from, e->clear_tag, status);
	}
	e->clear_from.id = 0;
}

void transfers_look_after(struct device *d){
	for(u32 i = CONTROL_ENDPOINT_NUMBER; i <= d->last; i++){
		if(d->endpoints[i].exists && d->endpoints[i].state != endpoint_ready){
			look_after(d, &d->endpoints[i]);
		}
		if(d->endpoints[i].clear_from.id != 0){
			start_again(d, &d->endpoints[i]);
		}
	}
}

bool transfers_have_ends(const struct controller *c){
	for(u32 slot = 1; slot <= MAX_SLOTS; slot++){
		const struct device *d = c->devices[slot];
		for(u32 i = CONTROL_ENDPOINT_NUMBER; d != NULL && i <= d->last; i++){
			if(d->endpoints[i].state == endpoint_running && d->endpoints[i].ends != 0){
				return true;
			}
		}
	}
	return false;
}

usb_status control(struct device *d, u8 request_type, u8 request, u16 value, u16 index, void *data, u32 *length){
	struct endpoint *e = &d->endpoints[CONTROL_ENDPOINT_NUMBER];
	const usb_transfer t = {
		.time = CONTROL_TIME,
		.request_type = request_type,
		.request = request,
		.value = value,
		.index = index,
		.length = (length != NULL) ? *length : 0,
	};
	const usb_status started = transfer_start(d, e, (cap_id){ 0 }, &t, data);
	if(started != usb_ok){
		return started;
	}
	while(!e->done){
		look_after(d, e);
		if(!e->done){
			wait_for(d->controller, 10);
			handle_events(d->controller);
		}
	}
	if(e->result == usb_ok && length != NULL){
		*length -= e->missing;
		if(e->in){
			memcpy(data, data_of(e), *length);
		}
	}
	return e->result;
}
