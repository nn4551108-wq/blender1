struct ShaderData {
  int flag;
};

/* Like Cycles SVM: templates called with explicit, dependent template arguments. */
template<int mask> int node_eval(const ShaderData &sd, int x)
{
  return sd.flag + x + mask;
}

template<int mask> void node_write(ShaderData &sd)
{
  sd.flag = mask;
}

template<int mask> int eval_nodes(ShaderData &sd)
{
  node_write<mask>(sd);
  return node_eval<mask>(sd, 1);
}

int shade()
{
  ShaderData sd = {1};
  return eval_nodes<3>(sd);
}

/* Dependent state argument, like ConstIntegratorGenericState in Cycles. */
template<int mask, typename State> int node_state(State state, const ShaderData &sd)
{
  return int(state) + sd.flag + mask;
}

template<typename State> int eval_state(State state, const ShaderData &sd)
{
  return node_state<1>(state, sd);
}

int shade_state()
{
  ShaderData sd = {2};
  return eval_state(1, sd);
}
