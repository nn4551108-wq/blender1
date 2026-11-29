struct Data {
  int value;
};

static int get(const Data &data)
{
  return data.value;
}

static int get_null(const Data *data)
{
  return data->value;
}

/* Calls in inactive code are edited as text. */
static int caller(const Data &data)
{
#if 0
  Data local = {};
  const Data *ptr = &local;
  return get(data) + get(local) + get(*ptr) + get(*(ptr + 1)) + get_null(nullptr);
#endif
  return get(data) + get_null(&data);
}

int main()
{
  Data data = {};
  return caller(data);
}
