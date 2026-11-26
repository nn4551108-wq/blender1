/* Simulates ccl_private - an address space qualifier that expands to nothing on CPU. */
#define ccl_private

struct ShaderData {
  int flag;
  int num_closure;
};

void use_sd(ccl_private ShaderData *sd)
{
  sd->flag = 1;
  sd->num_closure = 2;
}

void caller()
{
  ShaderData sd;
  use_sd(&sd);
}
