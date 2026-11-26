struct Data {
  int value;
};

/* Already converted in a previous run. */
void use_data(Data &d)
{
  d.value = 42;
}

/* After the previous run, this now dereferences d to call use_data.
 * Should be converted to reference on this run. */
void pass_through(Data *d)
{
  use_data(*d);
}

/* Array-like usage: pointer used with subscript - should NOT be converted. */
void array_use(float *stack, int offset)
{
  stack[offset] = 1.0f;
}

/* Still only passes through - should NOT be converted. */
void array_pass_through(float *stack)
{
  array_use(stack, 0);
}

void caller()
{
  Data d;
  use_data(d);
  pass_through(&d);

  float buf[16];
  array_use(buf, 0);
  array_pass_through(buf);
}
