/* Function template specializations used as function pointers keep their signature. */
struct Context {
  int value;
};

template<int N> void color_fn(Context * /*C*/, float *r_color)
{
  r_color[0] = float(N);
}

using ColorFn = void (*)(Context *C, float *r_color);

static const ColorFn color_funcs[] = {
    color_fn<0>,
    color_fn<1>,
    nullptr,
};

void test(Context *C, float *r_color)
{
  color_funcs[0](C, r_color);
}
