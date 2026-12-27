//              ---- registers.h ----
// this source code (making up part of the xhci driver)
// is copyright 2008 ScottNZ LTD, ALL RIGHTS RESERVED
// this code is covered by the BGL (BFOS Global License)

// What an xHCI controller has, from its specification (version 1.2). Its registers are in four parts

#ifndef registers_h
#define registers_h

#include "sys/types.h"

// ---- What it can do ----
#define CAP_LENGTH 0x00 // (the first byte: where the operational ones start. The version's the top half)
#define CAP_PARAMS1 0x04
#define PARAMS1_SLOTS(p) ((p) & 0xFF)
#define PARAMS1_PORTS(p) ((p) >> 24)
#define CAP_PARAMS2 0x08
#define PARAMS2_SCRATCHPADS(p) (((p) >> 16 & 0x3E0) | (p) >> 27)
#define CAP_HCC1 0x10
#define HCC1_BIG_CONTEXTS 0x04 // (they're 64 bytes)
#define HCC1_EXTENDED(p) ((p) >> 16 << 2) // where the list of these is
#define CAP_DOORBELLS 0x14
#define CAP_RUNTIME 0x18

// The list of extended capabilities: what each one is, and how far it is to the next (in 32-bit words)
#define EXTENDED_ID(e) ((e) & 0xFF)
#define EXTENDED_NEXT(e) ((e) >> 8 & 0xFF)
#define EXTENDED_LEGACY 1 // who has it: the BIOS, or us ?
#define LEGACY_BIOS (1u << 16)
#define LEGACY_OS (1u << 24)
#define LEGACY_CONTROL 0x04 // (after it: when the BIOS is told about things)
#define LEGACY_CONTROL_KEEP 0x000E1FEE // (the rest are its interrupts)
#define LEGACY_CONTROL_CLEAR 0xE0000000
#define EXTENDED_PROTOCOL 2 // which ports are USB 2's, and which 3's ?
#define PROTOCOL_MAJOR(e) ((e) >> 24)
#define PROTOCOL_PORTS 0x08 // (after it)
#define PROTOCOL_FIRST(p) ((p) & 0xFF)
#define PROTOCOL_COUNT(p) ((p) >> 8 & 0xFF)

// ---- Operational ----
#define OP_COMMAND 0x00
#define COMMAND_RUN 0x01
#define COMMAND_RESET 0x02
#define COMMAND_INTERRUPTS 0x04
#define OP_STATUS 0x04
#define STATUS_HALTED 0x01
#define STATUS_HOST_ERROR 0x04
#define STATUS_INTERRUPT 0x08
#define STATUS_PORT 0x10
#define STATUS_NOT_READY 0x800
#define STATUS_ERROR 0x1000
#define OP_PAGE_SIZE 0x08
#define OP_COMMAND_RING 0x18 // (64 bits)
#define OP_CONTEXTS 0x30 // (64 bits)
#define OP_CONFIG 0x38 // how many slots we use
#define OP_PORT(n) (0x400 + ((n) - 1) * 0x10) // (they're from 1)
#define PORT_CONNECTED 0x1
#define PORT_ENABLED 0x2
#define PORT_RESET 0x10
#define PORT_LINK(p) ((p) >> 5 & 0xF)
#define LINK_INACTIVE 6
#define LINK_COMPLIANCE 10
#define PORT_POWER 0x200
#define PORT_SPEED(p) ((p) >> 10 & 0xF)
#define PORT_CONNECT_CHANGED 0x20000
#define PORT_CHANGES 0xFE0000 // (writing a 1 clears each)
#define PORT_WARM_RESET 0x80000000
#define PORT_KEEP 0x0E00C200 // (what else has to be written back as it is)

// ---- Runtime ----
#define RUN_INTERRUPTER 0x20 // (we only use the first)
#define INTERRUPTER_MANAGEMENT 0x00
#define MANAGEMENT_PENDING 1
#define MANAGEMENT_ENABLE 2
#define INTERRUPTER_MODERATION 0x04
#define INTERRUPTER_TABLE_SIZE 0x08
#define INTERRUPTER_TABLE 0x10 // (64 bits)
#define INTERRUPTER_DEQUEUE 0x18 // (64 bits)
#define DEQUEUE_BUSY 0x08

// ---- What's in rings: things to do, and what's happened ----
struct trb {
	u64 parameter;
	u32 status;
	u32 control;
};
#define TRB_CYCLE 0x1 // (whose is it ? What this means changes each time around the ring)
#define TRB_TOGGLE 0x2 // (a link: that changes here)
#define TRB_SHORT 0x4 // tell us if there's less than that
#define TRB_TELL 0x20 // tell us when it's done
#define TRB_IMMEDIATE 0x40 // the data's in the parameter
#define TRB_IN 0x10000 // (data and status)
#define TRB_TYPE(t) ((u32)(t) << 10)
#define TRB_GET_TYPE(control) ((control) >> 10 & 0x3F)
#define TRB_NORMAL 1
#define TRB_SETUP 2
#define SETUP_NO_DATA 0
#define SETUP_OUT (2u << 16)
#define SETUP_IN (3u << 16)
#define TRB_DATA 3
#define TRB_STATUS 4
#define TRB_LINK 6
// (commands)
#define TRB_ENABLE_SLOT 9
#define TRB_DISABLE_SLOT 10
#define TRB_ADDRESS_DEVICE 11
#define TRB_CONFIGURE 12
#define TRB_EVALUATE 13
#define TRB_RESET_ENDPOINT 14
#define TRB_STOP_ENDPOINT 15
#define TRB_SET_DEQUEUE 16
#define TRB_SLOT(s) ((u32)(s) << 24)
#define TRB_ENDPOINT(e) ((u32)(e) << 16)
// (events)
#define TRB_TRANSFER_EVENT 32
#define TRB_COMMAND_EVENT 33
#define TRB_PORT_EVENT 34
#define EVENT_CODE(status) ((status) >> 24)
#define EVENT_LENGTH(status) ((status) & 0xFFFFFF) // (how much wasn't done)
#define EVENT_SLOT(control) ((control) >> 24)
#define EVENT_ENDPOINT(control) ((control) >> 16 & 0x1F)
#define CODE_SUCCESS 1
#define CODE_STALL 6
#define CODE_SHORT 13
#define CODE_STOPPED 26 // (and the next two)
#define CODE_STOPPED_SHORT 28

// ---- Contexts: what it knows about a device, and each endpoint. (8 words, and then 8 more if they're big) ----
#define SLOT0_ROUTE(r) (r)
#define SLOT0_SPEED(s) ((u32)(s) << 20)
#define SLOT0_MANY_TTS (1u << 25)
#define SLOT0_HUB (1u << 26)
#define SLOT0_LAST(e) ((u32)(e) << 27) // the last endpoint
#define SLOT1_ROOT_PORT(p) ((u32)(p) << 16)
#define SLOT1_PORTS(n) ((u32)(n) << 24) // (a hub's)
#define SLOT2_TT(slot, port) ((u32)(slot) | (u32)(port) << 8) // which fast hub talks to this slow device
#define SLOT2_THINK(t) ((u32)(t) << 16)
#define ENDPOINT0_INTERVAL(i) ((u32)(i) << 16)
#define ENDPOINT1_TYPE(t) ((u32)(t) << 3)
#define ENDPOINT1_ERRORS (3u << 1) // try that many times
#define ENDPOINT1_BURST(b) ((u32)(b) << 8)
#define ENDPOINT1_PACKET(p) ((u32)(p) << 16)
#define ENDPOINT4_AVERAGE(l) (l)
#define ENDPOINT4_INTERVAL_MAX(l) ((u32)(l) << 16)
#define CONTROL_ENDPOINT 4 // (its type. The others are USB's, and 4 more if they're from the device)

#endif
