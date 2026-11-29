struct Data {
  int a;
  int b;
};

/* Only member access in inactive code, edited as text. */
static int get(const Data *data)
{
#if 0
  return data->a + data->b + 2 * (*data).a;
#endif
  return data->a;
}

/* Passed on in inactive code to an unknown function, which keeps taking a pointer. */
static int other(const Data *data)
{
#if 0
  return use(data);
#endif
  return data->a;
}

/* Unnamed, used by its commented name in inactive code. */
static int unnamed(const Data * /*data*/)
{
#if 0
  return data->a;
#endif
  return 0;
}

int main()
{
  Data d = {};
  return get(&d) + other(&d) + unnamed(&d);
}
