/* Expressions starting with tokens from a macro body can't be edited there. */
struct Prop {
  int len;
};

static Prop *array_get(Prop *prop)
{
  return prop;
}

#define GETPROP(prop, i) &(array_get(prop)[i])

static void clear(Prop *prop)
{
  prop->len = 0;
}

Prop *get_index(Prop *prop, int index)
{
  return GETPROP(prop, index);
}

void clear_all(Prop *prop)
{
  for (int i = 0; i < prop->len; i++) {
    clear(GETPROP(prop, i));
  }
}
