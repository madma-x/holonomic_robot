# Native test of protocol.c + bridge_logic.c (no pico-sdk): `make test`.
CFLAGS = -std=c11 -Wall -Wextra -pedantic -O1 -g -fsanitize=address,undefined -I../src -DNATIVE_TEST

test: test_native
	./test_native

test_native: test_native.c vectors.h ../src/protocol.c ../src/bridge_logic.c
	$(CC) $(CFLAGS) -o $@ test_native.c ../src/protocol.c ../src/bridge_logic.c

vectors.h: gen_vectors.py
	python3 gen_vectors.py

clean:
	rm -f test_native
