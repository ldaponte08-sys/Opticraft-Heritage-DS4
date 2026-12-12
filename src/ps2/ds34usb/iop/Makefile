IOP_BIN = ds34usb.irx
IOP_OBJS = ds34usb_iop.o ds34usb.o ds34common.o padmacro.o imports.o

IOP_CFLAGS += -Wall -O2 -fno-builtin-memcpy -fno-builtin-memset
IOP_INCS += -I.

all: $(IOP_BIN)

include $(PS2SDK)/Defs.make
include $(PS2SDK)/samples/Makefile.iopglobal
