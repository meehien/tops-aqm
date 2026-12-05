# host unit tests of aqm.c and parse.h: make -C test
CFLAGS = -O2 -g -Wall -Wextra -Wno-unused-parameter -fsanitize=undefined -fno-sanitize-recover=undefined

test: test.c ../aqm.c ../aqm.h ../parse.h
	$(CC) $(CFLAGS) -o $@ test.c ../aqm.c
	./test

clean:
	rm -f test
