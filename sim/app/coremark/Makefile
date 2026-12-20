TARGET := coremark
ITERATIONS ?= 5000
SRCS += $(shell find port -name "*.[cS]")
SRCS += $(shell find repo -maxdepth 1 -name "*.c")

INCS += port
INCS += repo

include ../build.c.mk

CFLAGS += -DFLAGS_STR=\"$(OPTFLAGS)\"
CFLAGS += -DPERFORMANCE_RUN=1
CFLAGS += -DITERATIONS=$(ITERATIONS)
CFLAGS += -DCLOCKS_PER_SEC=100000000
