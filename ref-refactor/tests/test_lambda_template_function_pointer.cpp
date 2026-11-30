/* Lambdas in templates converted to function pointers in instantiations keep their signature. */
struct Context {
  int value;
};

struct OperatorType {
  int (*exec)(Context *C, int *op);
};

template<typename T> void define(OperatorType *ot)
{
  ot->exec = [](Context *C, int *op) -> int { return T::value + *op + (C ? 1 : 0); };
}

struct Accessor {
  static constexpr int value = 1;
};

int test(OperatorType *ot, Context *C, int *op)
{
  define<Accessor>(ot);
  return ot->exec(C, op);
}
