/* Functions assigned to function pointers are converted together with the
 * function pointer type and calls through it. */
#include <cstdlib>
#include <functional>

struct Context {
  int value;
};
struct Operator {
  int result;
};

struct OperatorType {
  int (*exec)(const Context &C, Operator &op);
  bool (*poll)(const Context &C);
};

static int add_exec(const Context &C, Operator &op)
{
  op.result = C.value + 1;
  return 0;
}

static int sub_exec(const Context &C, Operator &op)
{
  op.result = C.value - 1;
  return 0;
}

static bool poll_value(const Context &C)
{
  return C.value > 0;
}

void register_add(OperatorType &ot)
{
  ot.exec = add_exec;
  ot.poll = poll_value;
}

void register_sub(OperatorType &ot)
{
  ot.exec = &sub_exec;
}

int run(OperatorType &ot, const Context *C, Operator *op)
{
  if (ot.poll && !ot.poll(*C)) {
    return 1;
  }
  return ot.exec(*C, *op);
}

/* Typedef of a function pointer type, and an array of them. */
using CompareFn = int (*)(const int &a, const int &b);

static int compare_ints(const int &a, const int &b)
{
  return a - b;
}

static const CompareFn compare_funcs[] = {compare_ints, nullptr};

int compare(const int *a, const int *b)
{
  return compare_funcs[0](*a, *b);
}

/* Passed to std::function, which can't change. */
struct Data {
  int value;
};

static void visit_data(Data *data)
{
  data->value++;
}

void visit(Data *data)
{
  std::function<void(Data *)> fn = visit_data;
  fn(data);
}

/* Passed to an external function with a fixed signature. */
static int compare_qsort(const void *a, const void *b)
{
  return *static_cast<const int *>(a) - *static_cast<const int *>(b);
}

void sort(int *values, int num)
{
  qsort(values, size_t(num), sizeof(int), compare_qsort);
}
