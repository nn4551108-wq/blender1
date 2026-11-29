struct Data {
  int value;
};

static int g_count = 0;

/* Callback data, dereferenced unconditionally after the cast. */
static int compare(const void *a, const void *b)
{
  const Data *data_a = (const Data *)a;
  const Data *data_b = (const Data *)b;
  return data_a->value - data_b->value;
}

/* Only dereferenced conditionally, can be null. */
static int maybe(const void *a)
{
  const Data *data = (const Data *)a;
  if (g_count) {
    return data->value;
  }
  return 0;
}

/* Element of a buffer, dereferenced unconditionally. */
static float element(const float *buffer, const int offset)
{
  const float *value = buffer + offset;
  return *value;
}

int main()
{
  Data a = {1}, b = {2};
  const float buffer[2] = {1.0f, 2.0f};
  return compare(&a, &b) + maybe(nullptr) + int(element(buffer, 1));
}
