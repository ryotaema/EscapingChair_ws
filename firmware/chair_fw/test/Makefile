# PC 上のテスト（Pico の SDK は使わない）
CFLAGS = -std=c11 -Wall -Wextra -Werror -O1 -g -fsanitize=address,undefined
SRC = ../src/proto.c ../src/control.c test_main.c

run: test_fw
	./test_fw

test_fw: $(SRC) ../src/proto.h ../src/control.h
	$(CC) $(CFLAGS) -o $@ $(SRC)

clean:
	rm -f test_fw
.PHONY: run clean
