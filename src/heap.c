#include "search.h"

static int earlier(Entry a, Entry b)
{
    return a.cost < b.cost || (a.cost == b.cost && a.node < b.node);
}

void heap_push(Heap *heap, Entry entry)
{
    size_t i = heap->size++;
    while (i > 0) {
        size_t parent = (i - 1) / 2;
        if (!earlier(entry, heap->items[parent]))
            break;
        heap->items[i] = heap->items[parent];
        i = parent;
    }
    heap->items[i] = entry;
}

Entry heap_pop(Heap *heap)
{
    Entry first = heap->items[0];
    Entry last = heap->items[--heap->size];
    size_t i = 0;
    while (2 * i + 1 < heap->size) {
        size_t child = 2 * i + 1;
        if (child + 1 < heap->size && earlier(heap->items[child + 1], heap->items[child]))
            child++;
        if (!earlier(heap->items[child], last))
            break;
        heap->items[i] = heap->items[child];
        i = child;
    }
    heap->items[i] = last;
    return first;
}
