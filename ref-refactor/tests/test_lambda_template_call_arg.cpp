/* Lambdas in templates passed to function pointer parameters. */
struct OperatorType {
  int flag;
};

void operatortype_append(void (*opfunc)(OperatorType *ot))
{
  OperatorType ot{};
  opfunc(&ot);
}

static void define_basic(OperatorType *ot)
{
  ot->flag = 1;
}

template<typename T> void make_operator()
{
  operatortype_append([](OperatorType *ot) { ot->flag = T::value; });
}

struct Accessor {
  static constexpr int value = 2;
};

void test()
{
  operatortype_append(define_basic);
  make_operator<Accessor>();
}
