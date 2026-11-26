struct ShaderData {
  int object;
};

/* Macro with another definition in inactive code, like kernel_data_fetch. */
#if 0
#  define FETCH(x) gpu_fetch(x)
#else
#  define FETCH(x) (x)
#endif

/* Dereferenced inside the argument: reference is fine, const is not known. */
int read(ShaderData *sd)
{
  return FETCH(sd->object) + sd->object;
}

/* The pointer itself is passed to the macro: both blocked. */
int pass(ShaderData *sd)
{
  return FETCH(sd)->object;
}

int caller()
{
  ShaderData sd = {1};
  return read(&sd) + pass(&sd);
}
