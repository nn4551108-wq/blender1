struct Data {
  int value;
};

static int offset()
{
  return 1;
}

/* Only dereferenced conditionally, callers must prove non-null. */
static int convert(const Data *data, const int value)
{
  return value ? data->value : 0;
}

Data *find_data();

/* Dereferenced in another argument that also calls a function, which can't
 * change the unmodified parameter. */
static int caller(const Data *data, const bool flag)
{
  if (flag) {
    return convert(data, data->value + offset());
  }
  return 0;
}

int main()
{
  return caller(find_data(), true);
}

Data *find_data()
{
  return nullptr;
}
