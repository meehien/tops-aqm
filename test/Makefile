# host unit tests of aqm.c, sta.c and parse.h: make -C test
CFLAGS = -O2 -g -Wall -Wextra -Wno-unused-parameter -fsanitize=undefined -fno-sanitize-recover=undefined

test: test.c ../aqm.c ../sta.c ../aqm.h ../sta.h ../parse.h
	$(CC) $(CFLAGS) -o $@ test.c ../aqm.c ../sta.c
	./test

clean:
	rm -f test
