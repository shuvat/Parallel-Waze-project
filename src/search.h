#ifndef SEARCH_H
#define SEARCH_H

#include "graph.h"

typedef struct {
    NodeId node;
    TimeMs cost;
} Entry;

typedef struct {
    Entry *items;
    size_t size;
} Heap;

void heap_push(Heap *heap, Entry entry);
Entry heap_pop(Heap *heap);

typedef struct {
    TimeMs *dist;
    EdgeId *parent;
    NodeId *touched;
    size_t count;
    Heap heap;
} Search;

int search_init(Search *s, const RoadGraph *g);
void search_destroy(Search *s);
void dijkstra(Search *s, const RoadGraph *g, const TimeMs *times, Request request);
RouteStatus build_path(const Search *s, const RoadGraph *g, Request request, Path *path);

#endif
