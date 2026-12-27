//              ---- memory.c ----
// this source code (making up part of the xhci driver)
// is copyright 2008 ScottNZ LTD, ALL RIGHTS RESERVED
// this code is covered by the BGL (BFOS Global License)

// The memory that the controller uses too. It comes in blocks of 64 KB, and none of what's in one can go past its end
// (the controller doesn't let some things do that)

#include "stdlib.h"
#include "string.h"
#include "extra/dma.h"

#include "xhci.h"

#define BLOCK_PAGES 16

struct block {
	struct block *next;
	u8 *at;
	u32 physical;
	u32 used; // (a bit for each page)
};

static struct block *blocks = NULL;
static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;

static struct block *new_block(void){
	struct block *b = calloc(1, sizeof(struct block));
	if(b != NULL && (b->at = dma_alloc(BLOCK_PAGES * PAGE, &b->physical)) == NULL){
		free(b);
		b = NULL;
	}
	if(b != NULL){
		b->next = blocks;
		blocks = b;
	}
	return b;
}

static bool find(struct block *b, struct memory *m){
	const u32 bits = (1u << m->pages) - 1;
	for(u32 i = 0; i + m->pages <= BLOCK_PAGES; i++){
		if(!(b->used & (bits << i))){
			b->used |= bits << i;
			m->at = b->at + i * PAGE;
			m->physical = b->physical + i * PAGE;
			return true;
		}
	}
	return false;
}

bool memory_get(struct memory *m, size_t size){
	bool found = false;
	*m = (struct memory){ .pages = (size + PAGE - 1) / PAGE };
	if(m->pages == 0 || m->pages > BLOCK_PAGES){
		return false;
	}
	pthread_mutex_lock(&lock);
	for(struct block *b = blocks; b != NULL && !found; b = b->next){
		found = find(b, m);
	}
	if(!found){
		struct block *b = new_block();
		found = (b != NULL && find(b, m));
	}
	pthread_mutex_unlock(&lock);
	if(found){
		memset(m->at, 0, m->pages * PAGE);
	}else{
		printf("XHCI: no memory\n");
	}
	return found;
}

void memory_free(struct memory *m){
	pthread_mutex_lock(&lock);
	for(struct block *b = blocks; b != NULL; b = b->next){
		if(m->at != NULL && m->physical >= b->physical && m->physical < b->physical + BLOCK_PAGES * PAGE){
			b->used &= ~(((1u << m->pages) - 1) << (m->physical - b->physical) / PAGE);
		}
	}
	pthread_mutex_unlock(&lock);
	*m = (struct memory){ NULL, 0, 0 };
}
