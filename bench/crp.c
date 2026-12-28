#include "compare.h"
#include "search.h"

#include <omp.h>
#include <stdlib.h>

typedef struct {
    size_t count;
    NodeId *boundary;
    int dirty;
} Cell;

struct Crp {
    const RoadGraph *g;
    int workers, cell_count;
    bool ready;
    Cell *cells;
    int *cell;
    TimeMs **row; // Each boundary vertex has a row of within-cell distances.
    Search *work;
};

static int bin(double value, double low, double high, int side)
{
    if (low == high)
        return 0;
    int i = (int)((value - low) / (high - low) * side);
    return i < side ? i : side - 1;
}

static void partition(Crp *c, int side)
{
    const RoadGraph *g = c->g;
    Junction lo = g->nodes[0], hi = lo;
    for (size_t v = 0; v < g->node_count; v++) {
        Junction p = g->nodes[v];
        if (p.lat < lo.lat) lo.lat = p.lat;
        if (p.lat > hi.lat) hi.lat = p.lat;
        if (p.lon < lo.lon) lo.lon = p.lon;
        if (p.lon > hi.lon) hi.lon = p.lon;
    }
    for (size_t v = 0; v < g->node_count; v++) {
        Junction p = g->nodes[v];
        c->cell[v] = bin(p.lat, lo.lat, hi.lat, side) * side + bin(p.lon, lo.lon, hi.lon, side);
    }
}

static bool is_boundary(const Crp *c, NodeId v)
{
    const RoadGraph *g = c->g;
    const Adjacency *out = &g->outgoing, *in = &g->incoming;
    for (size_t i = out->offset[v]; i < out->offset[v + 1]; i++)
        if (c->cell[g->roads[out->ids[i]].to] != c->cell[v])
            return true;
    for (size_t i = in->offset[v]; i < in->offset[v + 1]; i++)
        if (c->cell[g->roads[in->ids[i]].from] != c->cell[v])
            return true;
    return false;
}

Crp *crp_create(const RoadGraph *g, int side, int workers)
{
    if (!g || side < 1 || side > 1024 || workers < 1)
        return NULL;
    Crp *c = calloc(1, sizeof(Crp));
    if (!c)
        return NULL;
    c->g = g;
    c->workers = workers;
    c->cell_count = side * side;
    c->cells = calloc(c->cell_count, sizeof(Cell));
    c->cell = malloc(g->node_count * sizeof(int));
    c->row = calloc(g->node_count, sizeof(TimeMs *));
    c->work = calloc(workers, sizeof(Search));
    if (!c->cells || !c->cell || !c->row || !c->work)
        goto error;
    partition(c, side);
    for (size_t v = 0; v < g->node_count; v++) {
        if (!is_boundary(c, v))
            continue;
        Cell *cell = &c->cells[c->cell[v]];
        NodeId *ids = realloc(cell->boundary, (cell->count + 1) * sizeof(NodeId));
        if (!ids)
            goto error;
        cell->boundary = ids;
        ids[cell->count++] = v;
    }
    size_t capacity = g->edge_count + 1;
    for (int i = 0; i < c->cell_count; i++) {
        Cell *cell = &c->cells[i];
        for (size_t j = 0; j < cell->count; j++) {
            NodeId v = cell->boundary[j];
            c->row[v] = malloc(cell->count * sizeof(TimeMs));
            if (!c->row[v])
                goto error;
            capacity += cell->count;
        }
    }
    for (int i = 0; i < workers; i++)
        if (search_init(&c->work[i], g))
            goto error;
    // Only the query workspace can push overlay edges in addition to roads.
    Entry *heap = realloc(c->work[0].heap.items, capacity * sizeof(Entry));
    if (!heap)
        goto error;
    c->work[0].heap.items = heap;
    return c;
error:
    crp_destroy(c);
    return NULL;
}

void crp_destroy(Crp *c)
{
    if (!c)
        return;
    if (c->cells)
        for (int i = 0; i < c->cell_count; i++)
            free(c->cells[i].boundary);
    if (c->row)
        for (size_t v = 0; v < c->g->node_count; v++)
            free(c->row[v]);
    if (c->work)
        for (int i = 0; i < c->workers; i++)
            search_destroy(&c->work[i]);
    free(c->work);
    free(c->row);
    free(c->cell);
    free(c->cells);
    free(c);
}

static void relax(Search *s, NodeId v, TimeMs start, TimeMs cost)
{
    if (start >= s->dist[v] || cost >= s->dist[v] - start)
        return;
    if (s->dist[v] == UINT64_MAX)
        s->touched[s->count++] = v;
    s->dist[v] = start + cost;
    heap_push(&s->heap, (Entry){v, start + cost});
}

// With no target, stay inside the source cell to build a boundary row.
// A query expands real roads in endpoint cells and shortcuts elsewhere.
static void search(const Crp *c, const TimeMs *times, Search *s, NodeId from, NodeId to)
{
    for (size_t i = 0; i < s->count; i++)
        s->dist[s->touched[i]] = UINT64_MAX;
    s->heap.size = s->count = 0;
    relax(s, from, 0, 0);
    const Adjacency *adj = &c->g->outgoing;
    while (s->heap.size) {
        Entry e = heap_pop(&s->heap);
        NodeId u = e.node;
        if (e.cost != s->dist[u])
            continue;
        if (u == to)
            break;
        int id = c->cell[u];
        bool overlay = to != UINT32_MAX && id != c->cell[from] && id != c->cell[to];
        for (size_t i = adj->offset[u]; i < adj->offset[u + 1]; i++) {
            EdgeId edge = adj->ids[i];
            NodeId v = c->g->roads[edge].to;
            bool crossing = id != c->cell[v];
            if ((to == UINT32_MAX && crossing) || (overlay && !crossing))
                continue;
            relax(s, v, e.cost, times[edge]);
        }
        if (overlay) {
            const Cell *cell = &c->cells[id];
            for (size_t j = 0; j < cell->count; j++)
                relax(s, cell->boundary[j], e.cost, c->row[u][j]);
        }
    }
}

void crp_customize(Crp *c, const TimeMs *times, const Update *changes, size_t n)
{
    for (int i = 0; i < c->cell_count; i++)
        c->cells[i].dirty = !c->ready || changes == NULL;
    for (size_t i = 0; changes && i < n; i++) {
        Road road = c->g->roads[changes[i].edge];
        if (c->cell[road.from] == c->cell[road.to])
            c->cells[c->cell[road.from]].dirty = 1;
    }
    #pragma omp parallel for num_threads(c->workers) schedule(dynamic) if(c->workers > 1)
    for (int i = 0; i < c->cell_count; i++) {
        Cell *cell = &c->cells[i];
        if (!cell->dirty)
            continue;
        Search *s = &c->work[omp_get_thread_num()];
        for (size_t j = 0; j < cell->count; j++) {
            NodeId v = cell->boundary[j];
            search(c, times, s, v, UINT32_MAX);
            for (size_t k = 0; k < cell->count; k++)
                c->row[v][k] = s->dist[cell->boundary[k]];
        }
    }
    c->ready = true;
}

TimeMs crp_distance(Crp *c, const TimeMs *times, Request q)
{
    if (!c->ready || q.from >= c->g->node_count || q.to >= c->g->node_count)
        return UINT64_MAX;
    search(c, times, &c->work[0], q.from, q.to);
    return c->work[0].dist[q.to];
}
