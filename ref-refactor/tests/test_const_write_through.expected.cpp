struct float3 {
    float x, y, z;
};

struct int4 {
    int x, y, z, w;
};

// Write through deref to struct member - should NOT add const
void write_struct_member(float3 *out) {
    out->x = 1.0f;
    out->y = 2.0f;
    out->z = 3.0f;
}

// Write through deref with assignment - should NOT add const
void write_struct_assign(float3 *out, float3 in) {
    *out = in;
}

// Output ref parameter - should NOT add const
void get_values(float3 &out_a, float3 &out_b) {
    out_a.x = 1.0f;
    out_b.x = 2.0f;
}

// Write through pointer to int member - should NOT add const
void write_int4(int4 *i) {
    i->x = 1;
    i->y = 2;
}

// Multiple outputs, some read-only - mixed
void mixed_params(const float3 *in, float3 *out) {
    *out = *in;
}

// Non-const method call - should NOT add const
struct Obj {
    void mutate();
    void observe() const;
};

void call_non_const(Obj *o) {
    o->mutate();
}

void call_const(const Obj *o) {
    o->observe();
}

// Template ctor passing to base - should NOT add const
struct MemBase {
    MemBase(int *p, const char *name);
};

template<typename T>
struct MemDerived : MemBase {
    MemDerived(int *p) : MemBase(p, "test") {}
};

// CXXOperatorCallExpr arg offset - should NOT add const
// (pixel is arg[1] due to implicit object at arg[0], maps to param[0])
template<typename FunctionType>
struct FuncWrapper {
    FunctionType func;
    template<typename... Args>
    auto operator()(Args... args) const {
        return func(args...);
    }
};

using WriteKernel = void (*)(float *, int);

void template_operator_call() {
    FuncWrapper<WriteKernel> func{nullptr};
    float *pixel = new float[10];
    func(pixel, 10);
    delete[] pixel;
}

// Implicit cast to void* - should NOT add const
#include <map>
void void_star_lookup(std::map<void*, int> &map, int *key) {
    auto it = map.find(key);
}

// Read-only pointer - SHOULD add const
void read_struct(const float3 *f) {
    float x = f->x;
}
