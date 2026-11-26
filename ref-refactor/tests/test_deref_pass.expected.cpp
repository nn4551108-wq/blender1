struct ShaderData {
  int flag;
};

/* Dereferences its parameter unconditionally. */
int *closure_alloc(ShaderData &sd, int size)
{
  sd.flag += size;
  return nullptr;
}

/* Passes the pointer unconditionally to a dereferencing parameter, so it is
 * dereferenced too, even though callers are unknown. */
void translucent_setup(ShaderData &sd, int weight)
{
  const int *data = closure_alloc(sd, weight);
  if (data) {
    sd.flag |= 1;
  }
}

/* Passed conditionally, no proof. */
void maybe_setup(ShaderData *sd, bool use)
{
  if (use) {
    closure_alloc(*sd, 1);
  }
}

void caller(ShaderData &unknown_a, ShaderData *unknown_b)
{
  translucent_setup(unknown_a, 1);
  maybe_setup(unknown_b, false);
}
