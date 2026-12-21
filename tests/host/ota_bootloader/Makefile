CC ?= cc
CFLAGS := -std=c11 -Wall -Wextra -Werror -g -O1 -DOTA_BL_HOST_TEST
ifneq ($(HOST_SANITIZERS),0)
CFLAGS += -fsanitize=address,undefined -fno-omit-frame-pointer
endif

SRC := ../../../src/system/ota_bootloader.c
BIN := test_ota_bootloader

.PHONY: check clean

check: $(BIN)
	./$(BIN)

$(BIN): test_ota_bootloader.c $(SRC) ../../../src/system/ota_bootloader.h
	$(CC) $(CFLAGS) -I../../../src/system test_ota_bootloader.c $(SRC) -o $@

clean:
	rm -f $(BIN)
