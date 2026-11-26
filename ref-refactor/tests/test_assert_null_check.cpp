#include <cassert>

#define BLI_assert(a) (void)((!(a)) ? (__builtin_trap(), 0) : 0)

struct Output {
  int value;
};

static void bypass(Output *output)
{
  assert(output);
  output->value = 1;
}

static void bypass_ne(Output *output)
{
  BLI_assert(output != nullptr);
  output->value = 2;
}

/* Not a plain null check, keep it. */
static void bypass_value(Output *output)
{
  assert(output && output->value);
  output->value = 3;
}

int main()
{
  Output output;
  bypass(&output);
  bypass_ne(&output);
  bypass_value(&output);
  return output.value;
}
