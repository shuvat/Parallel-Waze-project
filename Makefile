ifeq ($(shell uname),Darwin)
CC = gcc-15
else
CC = gcc
endif
CFLAGS = -std=c17 -O3 -Wall -Wextra -Wpedantic
CPPFLAGS = -Iinclude -Isrc
LDLIBS = -lm
SRC = src/graph.c src/heap.c src/dijkstra.c src/router.c src/alternatives.c
HEADERS = include/routing.h src/graph.h src/search.h

.PHONY: test clean
test: build/test_graph build/test_routes build/test_alternatives
	./build/test_graph
	./build/test_routes
	./build/test_alternatives

build/%: tests/%.c $(SRC) $(HEADERS) Makefile
	mkdir -p build
	$(CC) $(CPPFLAGS) $(CFLAGS) $< $(SRC) -o $@ $(LDLIBS)

clean:
	rm -rf build
