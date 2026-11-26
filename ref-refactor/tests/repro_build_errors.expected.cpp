#include <new>

struct Chunk {
    Chunk *next;
    int *begin;
};

void *my_alloc(int size);

void test_placement_new(void *buffer, Chunk *other) {
    Chunk *c = new (buffer) Chunk();
    if (c) {
        c->begin = nullptr;
    }
    c = nullptr; // Reassignment forces pointer
    if (other) other->begin = nullptr; // Mutation
}

struct Allocator {
    void *allocate(int s);
};

void test_alloc_cast(Allocator &alloc) {
    void *buf = alloc.allocate(10);
    void **ptrs = static_cast<void**>(buf);
}

template <typename T>
struct Container {
    void clear() const {}
};

template <typename T>
struct Wrapper {
    Container<T> ids;
};

template <typename T>
void test_template_mutation(Wrapper<T> *w) {
    w->ids.clear();
    delete w;
}

void instantiate() {
    test_template_mutation<int>(nullptr);
}
