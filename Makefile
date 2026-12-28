ifeq ($(shell uname),Darwin)
CC = gcc-15
else
CC = gcc
endif
CFLAGS = -std=c17 -O3 -Wall -Wextra -Wpedantic
CPPFLAGS = -Iinclude -Isrc
LDLIBS = -lm
SRC = src/graph.c
HEADERS = include/routing.h src/graph.h

.PHONY: test clean
test: build/test_graph
	./build/test_graph

build/%: tests/%.c $(SRC) $(HEADERS) Makefile
	mkdir -p build
	$(CC) $(CPPFLAGS) $(CFLAGS) $< $(SRC) -o $@ $(LDLIBS)

clean:
	rm -rf build
