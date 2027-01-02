# host tests of the pure joystick logic: make test
CFLAGS = -std=c11 -Wall -Wextra -Werror -O1 -g -fsanitize=address,undefined -I../logic
CFLAGS_RX = $(filter-out -I../logic,$(CFLAGS)) -I$(RX) -I.
LOGIC = ../logic/joy_frame.c ../logic/joy_core.c
BIN = build
test: $(BIN)/test_frame $(BIN)/test_core
	./$(BIN)/test_frame && ./$(BIN)/test_core
	@$(MAKE) --no-print-directory pair cockpit
$(BIN)/%: %.c $(LOGIC) ../logic/*.h tiny_test.h
	@mkdir -p $(BIN)
	$(CC) $(CFLAGS) -o $@ $< $(LOGIC) -lm

# Stick and receiver together. JOY_RECEIVER = a checkout of the ArduPilot fork with the receiver; it is not part of
# this repository (GPLv3), and without it this test is skipped.
RX = $(JOY_RECEIVER)/libraries/AP_HAL_Zephyr
RENAME = $(foreach f,crc16 encode_state encode_status decode_state decode_status parser_init parser_push,-Djoy_$(f)=rx_joy_$(f))
pair:
ifeq ($(JOY_RECEIVER),)
	@echo "SKIPPED: stick and receiver together (set JOY_RECEIVER to a checkout of the receiver)"
else
	@test -f $(RX)/joy_arb.c || { echo "JOY_RECEIVER: no $(RX)/joy_arb.c"; exit 1; }
	@for f in joy_frame.c joy_frame.h; do \
	    sed '1{/^\/\* COPY of .*\*\/$$/d;}' $(RX)/$$f | cmp - ../logic/$$f || { echo "FAIL: $$f of stick and receiver differ"; exit 1; }; done
	@mkdir -p $(BIN)
	for f in $(RX)/joy_arb.c $(RX)/joy_frame.c pair_rx.c; do \
	    $(CC) $(CFLAGS_RX) $(RENAME) -c -o $(BIN)/rx_$$(basename $$f .c).o $$f || exit 1; done
	$(CC) $(CFLAGS) -o $(BIN)/pair pair.c $(LOGIC) $(BIN)/rx_joy_arb.o $(BIN)/rx_joy_frame.o $(BIN)/rx_pair_rx.o -lm
	./$(BIN)/pair one_button.txt
endif

# The same list of cases through the cockpit's joystick.py. JOY_COCKPIT = the folder it lies in
cockpit:
ifeq ($(JOY_COCKPIT),)
	@echo "SKIPPED: one_button.txt through the cockpit (set JOY_COCKPIT to the folder of joystick.py)"
else
	python3 test_one_button.py $(JOY_COCKPIT)
endif
clean:
	rm -rf $(BIN)
.PHONY: test pair cockpit clean
