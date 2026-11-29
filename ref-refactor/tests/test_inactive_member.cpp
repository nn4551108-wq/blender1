struct Data {
  int a;
  int b;
};

/* Only member access in inactive code, edited as text. */
static int get(const Data *data)
{
#if 0
  return data->a + data->b;
#endif
  return data->a;
}

/* Passed on in inactive code, the callee is unknown. */
static int other(const Data *data)
{
#if 0
  return use(data);
#endif
  return data->a;
}

int main()
{
  Data d = {};
  return get(&d) + other(&d);
}
