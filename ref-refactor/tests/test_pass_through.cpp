struct Data {
  int value;
};

/* Helper that directly uses the pointer - should be converted. */
void use_data(Data *d)
{
  d->value = 42;
}

/* Only passes the pointer to a parameter that becomes a reference - converted too. */
void pass_through(Data *d)
{
  use_data(d);
}

/* Function that both dereferences and passes through - should be converted. */
void mixed_use(Data *d)
{
  d->value = 1;
  use_data(d);
}

/* Array-like usage: pointer used with subscript - should NOT be converted. */
void array_use(float *stack, int offset)
{
  stack[offset] = 1.0f;
}

/* Pass-through of array pointer - should NOT be converted. */
void array_pass_through(float *stack)
{
  array_use(stack, 0);
}

void caller()
{
  Data d;
  use_data(&d);
  pass_through(&d);
  mixed_use(&d);

  float buf[16];
  array_use(buf, 0);
  array_pass_through(buf);
}
