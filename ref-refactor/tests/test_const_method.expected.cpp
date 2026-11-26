struct Params {
  int hair_subdivisions = 2;

  /* Doesn't modify, can be const. */
  int curve_subdivisions() const
  {
    return 1 << hair_subdivisions;
  }

  /* Calls a method that becomes const, can be const too. */
  int twice() const
  {
    return 2 * curve_subdivisions();
  }

  /* Modifies, can't be const. */
  void set(int value)
  {
    hair_subdivisions = value;
  }

  /* Returns a mutable reference to a member. */
  int &get_ref()
  {
    return hair_subdivisions;
  }

  /* A const overload exists already. */
  int &data()
  {
    return hair_subdivisions;
  }
  const int &data() const
  {
    return hair_subdivisions;
  }

  /* Declared here, defined outside. */
  int quadruple() const;
};

int Params::quadruple() const
{
  return 4 * curve_subdivisions();
}

struct Node {
  virtual int closure_type() const
  {
    return 0;
  }
  virtual ~Node() = default;
};

struct BsdfNode : Node {
  int type = 1;
  int closure_type() const override
  {
    return type;
  }
};

/* Parameter becomes const once the methods it calls are const. */
int count(const Params &params, const Node &node)
{
  return params.twice() + node.closure_type();
}
