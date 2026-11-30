/* Template pointer parameters deduced as function pointers can't become const. */
template<typename T> static const char *function_string(T *func)
{
  return func ? "func" : "nullptr";
}

using RangeFunc = void (*)(int *min, int *max);

struct Prop {
  RangeFunc range;
  int *data;
};

const char *test(const Prop &prop)
{
  function_string(prop.data);
  return function_string(prop.range);
}
