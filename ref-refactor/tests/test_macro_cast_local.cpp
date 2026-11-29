struct Data {
  int value;
};

struct Storage {
  char bytes[sizeof(Data)];
};

#define AS_DATA(storage) ((Data *)(storage))
#define CALL(x) x

static int get(const Data *data)
{
  return data->value;
}

static int element(const Data *items, const int i)
{
  const Data *item = &items[i];
  return item->value;
}

int main()
{
  Storage storage = {};
  Data *data = AS_DATA(&storage);
  data->value = 1;
  Data items[2] = {};
  return CALL(get(data)) + element(items, 1);
}
