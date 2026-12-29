# host tests of the pure joystick logic: make test
CFLAGS = -std=c11 -Wall -Wextra -Werror -O1 -g -fsanitize=address,undefined -I../logic
LOGIC = ../logic/joy_frame.c ../logic/joy_core.c
BIN = build
test: $(BIN)/test_frame $(BIN)/test_core
	./$(BIN)/test_frame && ./$(BIN)/test_core
$(BIN)/%: %.c $(LOGIC) ../logic/*.h tiny_test.h
	@mkdir -p $(BIN)
	$(CC) $(CFLAGS) -o $@ $< $(LOGIC) -lm
clean:
	rm -rf $(BIN)
.PHONY: test clean
