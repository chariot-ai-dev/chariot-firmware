# host tests of the camera node's pure logic: make test
CFLAGS = -std=c11 -Wall -Wextra -Werror -O1 -g -fsanitize=address,undefined -fno-sanitize-recover=all -I../logic
LOGIC = ../logic/cam_frame.c ../logic/cam_lamps.c
BIN = build
test: $(BIN)/test_frame $(BIN)/test_lamps
	./$(BIN)/test_frame && ./$(BIN)/test_lamps
$(BIN)/%: %.c $(LOGIC) ../logic/*.h tiny_test.h golden.h
	@mkdir -p $(BIN)
	$(CC) $(CFLAGS) -o $@ $< $(LOGIC) -lm
clean:
	rm -rf $(BIN)
.PHONY: test clean
