/* Null passed in code after a noreturn call still blocks references. */
#include <cstdlib>

struct Data {
  int value;
};

void data_free(Data *data)
{
  data->value = 0;
}

void linker_workaround()
{
  abort();
  data_free(nullptr);
}

void test(Data &data)
{
  data_free(&data);
}
