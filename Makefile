MODULE_NAME = xhci
C_CODE = main.c controller.c memory.c ring.c transfer.c device.c hub.c
ASM_CODE =
CLEAN =
ALL_TARGETS =

LDOPTS = $(STAGING)/lib/libdevmgr.a
ALL_OBJS = $(STAGING)/lib/libdevmgr.a

include $(BUILD_HELPERS)/Makefile.user
