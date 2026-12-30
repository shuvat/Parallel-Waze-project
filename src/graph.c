#define _POSIX_C_SOURCE 200809L
#include "graph.h"

#include <ctype.h>
#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// Read exactly one record per line so malformed input cannot shift later IDs.
static bool parse_line(char *line, double *fields, int count)
{
    for (int i = 0; i < count; i++) {
        char *end;
        fields[i] = strtod(line, &end);
        if (end == line || !isfinite(fields[i]) || (*end && !isspace((unsigned char)*end)))
            return false;
        line = end;
    }
    while (isspace((unsigned char)*line))
        line++;
    return *line == '\0';
}

static bool parse_road(RoadGraph *g, char *line)
{
    double f[5];
    if (!parse_line(line, f, 5))
        return false;
    double from = f[0], to = f[1], length = f[2], speed = f[3], capacity = f[4];
    if (from < 0 || from >= g->node_count || from != floor(from) ||
        to < 0 || to >= g->node_count || to != floor(to) ||
        length <= 0 || speed <= 0 || capacity < 1 ||
        capacity > UINT32_MAX || capacity != floor(capacity))
        return false;

    double ms = ceil(3600 * length / speed);
    if (ms < 1 || ms >= (double)UINT64_MAX)
        return false;
    g->roads[g->edge_count++] = (Road){from, to, length, capacity, ms};
    return true;
}

static bool load_file(RoadGraph *g, const char *name, bool roads)
{
    FILE *file = fopen(name, "r");
    if (!file)
        return false;

    // Count rows first so both arrays can be allocated at their final size.
    size_t count = 0, size = 0;
    char *line = NULL;
    while (getline(&line, &size, file) >= 0)
        count++;
    bool ok = feof(file) && !ferror(file) && count <= UINT32_MAX;
    rewind(file);
    if (ok && roads) {
        g->roads = malloc(count * sizeof(Road));
        ok = count == 0 || g->roads != NULL;
    } else if (ok) {
        g->nodes = malloc(count * sizeof(Junction));
        ok = count > 0 && g->nodes != NULL;
    }

    for (size_t i = 0; ok && i < count; i++) {
        ssize_t len = getline(&line, &size, file);
        if (len < 0 || (size_t)len != strlen(line)) {
            ok = false;
        } else if (roads) {
            ok = parse_road(g, line);
        } else {
            double f[2];
            ok = parse_line(line, f, 2) && fabs(f[0]) <= 90 && fabs(f[1]) <= 180;
            if (ok)
                g->nodes[g->node_count++] = (Junction){f[0], f[1]};
        }
    }
    free(line);
    fclose(file);
    return ok;
}

static bool build_index(const RoadGraph *g, Adjacency *index, bool incoming)
{
    index->offset = calloc(g->node_count + 1, sizeof(size_t));
    index->ids = malloc(g->edge_count * sizeof(EdgeId));
    if (!index->offset || (g->edge_count && !index->ids))
        return false;

    for (size_t i = 0; i < g->edge_count; i++) {
        NodeId v = incoming ? g->roads[i].to : g->roads[i].from;
        index->offset[v + 1]++;
    }
    for (size_t i = 0; i < g->node_count; i++)
        index->offset[i + 1] += index->offset[i];

    size_t *next = malloc(g->node_count * sizeof(size_t));
    if (!next)
        return false;
    memcpy(next, index->offset, g->node_count * sizeof(size_t));
    for (size_t i = 0; i < g->edge_count; i++) {
        NodeId v = incoming ? g->roads[i].to : g->roads[i].from;
        index->ids[next[v]++] = i;
    }
    free(next);
    return true;
}

RoadGraph *graph_load(const char *nodes_file, const char *roads_file)
{
    if (!nodes_file || !roads_file)
        return NULL;
    RoadGraph *g = calloc(1, sizeof(RoadGraph));
    if (!g || !load_file(g, nodes_file, false) || !load_file(g, roads_file, true) ||
        !build_index(g, &g->outgoing, false) || !build_index(g, &g->incoming, true)) {
        graph_destroy(g);
        return NULL;
    }
    return g;
}

RoadGraph *graph_create(const Junction *nodes, size_t node_count,
                        const Road *roads, size_t road_count)
{
    if (!nodes || !node_count || node_count > UINT32_MAX || road_count > UINT32_MAX ||
        (road_count && !roads))
        return NULL;
    for (size_t i = 0; i < road_count; i++)
        if (roads[i].from >= node_count || roads[i].to >= node_count ||
            !(roads[i].length_m > 0) || !roads[i].capacity_vehicles ||
            !roads[i].free_flow_ms || roads[i].free_flow_ms == UINT64_MAX)
            return NULL;
    RoadGraph *g = calloc(1, sizeof(RoadGraph));
    if (!g)
        return NULL;
    g->nodes = malloc(node_count * sizeof(Junction));
    g->roads = malloc(road_count * sizeof(Road));
    if (!g->nodes || (road_count && !g->roads)) {
        graph_destroy(g);
        return NULL;
    }
    memcpy(g->nodes, nodes, node_count * sizeof(Junction));
    if (road_count)
        memcpy(g->roads, roads, road_count * sizeof(Road));
    g->node_count = node_count;
    g->edge_count = road_count;
    if (!build_index(g, &g->outgoing, false) || !build_index(g, &g->incoming, true)) {
        graph_destroy(g);
        return NULL;
    }
    return g;
}

size_t graph_node_count(const RoadGraph *g) { return g->node_count; }
size_t graph_edge_count(const RoadGraph *g) { return g->edge_count; }

const Junction *graph_node(const RoadGraph *g, NodeId id)
{
    return id < g->node_count ? &g->nodes[id] : NULL;
}

const Road *graph_edge(const RoadGraph *g, EdgeId id)
{
    return id < g->edge_count ? &g->roads[id] : NULL;
}

void graph_destroy(RoadGraph *g)
{
    if (!g)
        return;
    free(g->outgoing.ids);
    free(g->outgoing.offset);
    free(g->incoming.ids);
    free(g->incoming.offset);
    free(g->nodes);
    free(g->roads);
    free(g);
}
