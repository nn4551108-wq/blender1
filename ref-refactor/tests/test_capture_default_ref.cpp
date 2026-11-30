/* Copy captures next to a "&" default capture. */
struct Curve {
  int flag;
};

template<typename F> void call(F f)
{
  f();
}

void reset(Curve *curve, int value)
{
  int other = value;
  call([&, curve]() { curve->flag = other; });
  call([&, curve, value]() { curve->flag = other + value; });
}

void test(Curve &curve)
{
  reset(&curve, 1);
}
