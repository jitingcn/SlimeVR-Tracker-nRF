CC ?= cc
SOURCE_ROOT ?= ../../..
CFLAGS ?= -O1 -g -std=c11 -Wall -Wextra -Werror
CFLAGS += -fsanitize=address,undefined -fno-sanitize-recover=undefined -I. -I$(SOURCE_ROOT)/src/sensor/magneto
LDLIBS += -lm -fsanitize=address,undefined
LDFLAGS +=

SOURCES := test_magneto.c $(SOURCE_ROOT)/src/sensor/magneto/magneto1_4.c
HEADERS := zephyr/kernel.h $(SOURCE_ROOT)/src/sensor/magneto/magneto1_4.h

# Always rebuild this small probe: SOURCE_ROOT and LEGACY may change without
# source timestamps changing when comparing a preserved snapshot.
.PHONY: check clean test_magneto
check: test_magneto
	./test_magneto

test_magneto: $(SOURCES) $(HEADERS)
	$(CC) $(CFLAGS) -o $@ test_magneto.c $(LDFLAGS) $(LDLIBS)

clean:
	$(RM) test_magneto test_magneto.o magneto1_4.o
