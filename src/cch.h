#ifndef CCH_H
#define CCH_H

#include "graph.h"

// A directed shortcut expands to either one road or two shorter shortcuts.
typedef struct Segment {
    TimeMs cost;
    EdgeId edge;
    const struct Segment *left, *right;
} Segment;

typedef struct {
    NodeId to;
    Segment up, down;
} Arc;

// Both input arcs start at the same lower-ranked junction.
typedef struct {
    Arc *first, *second, *target;
} Triangle;

typedef struct {
    Arc *arcs;
    size_t count;
    NodeId rank, parent;
    size_t level;
    int dirty;
    Triangle *triangles;
    size_t triangle_count;
} CchNode;

typedef struct {
    size_t count;
    CchNode *nodes;
    NodeId *order;
    size_t levels, *offset;
    Segment **direct;
} Cch;

typedef struct {
    TimeMs cost;
    NodeId previous;
    const Segment *segment;
} Label;

Cch *cch_build(const RoadGraph *g);
void cch_destroy(Cch *cch);
int cch_prepare(Cch *cch, const RoadGraph *g);
void cch_customize(Cch *cch, const RoadGraph *g, const TimeMs *times, int workers);
size_t cch_update(Cch *cch, const RoadGraph *g, const TimeMs *times,
                  const Update *changes, size_t n, int workers);
TimeMs cch_distance(const Cch *cch, Label *labels, Request q, NodeId *meeting);
RouteStatus cch_query(const Cch *cch, Label *labels, Request q, Path *path);

#endif
