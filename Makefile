ifeq ($(shell uname),Darwin)
CC = gcc-15
else
CC = gcc
endif
CFLAGS = -std=c17 -O3 -Wall -Wextra -Wpedantic
CPPFLAGS = -Iinclude -Isrc -Ibench
OPENMP = -fopenmp
LDLIBS = -lm
SRC = src/trips.c src/graph.c src/heap.c src/dijkstra.c src/router.c src/alternatives.c
SRC += src/cch_build.c src/cch_metric.c src/cch_query.c
OBJECTS = $(SRC:src/%.c=build/%.o)
HEADERS = include/trips.h include/routing.h src/graph.h src/search.h src/cch.h
TESTS = build/test_graph build/test_routes build/test_alternatives build/test_parallel build/test_cch build/test_compare build/test_trips

.PHONY: test library trips demo bench bench-map clean
test: $(TESTS) build/trips
	@for t in $(TESTS); do ./$$t || exit 1; done
	./build/trips

library: build/librouting.a

build/librouting.a: $(OBJECTS)
	$(AR) rcs $@ $^

build/%.o: src/%.c $(HEADERS) Makefile
	mkdir -p build
	$(CC) $(CPPFLAGS) $(CFLAGS) $(OPENMP) -c $< -o $@

trips: build/trips
	./build/trips

demo: build/demo
	./build/demo

bench: build/bench
	./build/bench

MAP ?= build/monaco
bench-map: build/map
	python3 bench/run_map.py "$(MAP)"

build/map: bench/map.c
build/test_compare build/map: bench/crp.c bench/delta.c bench/compare.h
build/trips: examples/trips.c
build/demo: examples/demo.c
build/bench: bench/routing.c
$(TESTS): build/%: tests/%.c

$(TESTS) build/demo build/trips build/bench build/map: build/librouting.a $(HEADERS) Makefile
	$(CC) $(CPPFLAGS) $(CFLAGS) $(OPENMP) $(filter %.c,$^) build/librouting.a -o $@ $(LDLIBS)

clean:
	rm -rf build
