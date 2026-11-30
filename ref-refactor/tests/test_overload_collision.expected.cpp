/* Making a parameter or method const must not make overloads collide. */
template<typename T> struct Span {
  T *data_;
  const T &operator[](int i) const
  {
    return data_[i];
  }
};

struct Item {
  int value = 0;
};

struct Owner {
  Item *items[4];
  Span<Item *> span;

  /* A const and a non-const overload: making the non-const one const would
   * leave two functions differing only in return type. */
  const Item *child(const Item &parent) const
  {
    return items[parent.value];
  }
  Item *child(Item &parent)
  {
    return items[parent.value];
  }

  /* Both could become const methods with a const parameter. */
  int count(const Item &parent) const
  {
    return parent.value;
  }
  int count(Item &parent)
  {
    return parent.value + 1;
  }

  /* Declared with "int", defined with "const int". */
  const Item &get(int index) const;
  Item &get(int index);

  /* Mutable data reached through a container of pointers. */
  Item &at(int index)
  {
    return *span[index];
  }
};

inline const Item &Owner::get(const int index) const
{
  return *items[index];
}

inline Item &Owner::get(const int index)
{
  return *items[index];
}

int use(Owner &owner, Item &item)
{
  const Owner &cowner = owner;
  return owner.child(item)->value + cowner.child(item)->value + owner.get(0).value +
         cowner.get(1).value + owner.at(0).value +
         owner.count(item);
}

/* Overloads that become ambiguous when a parameter becomes const, as the
 * other parameters convert from anything. */
struct AnyCallable {
  template<typename F> AnyCallable(F /*f*/) {}
};
struct ConstAnyCallable {
  template<typename F> ConstAnyCallable(F /*f*/) {}
};

int visit(const Owner &owner, ConstAnyCallable /*fn*/)
{
  return owner.items[0]->value;
}

int visit(Owner &owner, AnyCallable /*fn*/)
{
  return owner.items[0]->value;
}

int visit_all(Owner &owner)
{
  return visit(owner, [](const Item & /*item*/) {});
}

/* Calling the const overload after making a variable const must not change
 * the return type. */
struct Bag {
  int value;
};

struct Strip {
  Bag bags[2];
  const Bag &bag(int index) const
  {
    return bags[index];
  }
  Bag &bag(int index)
  {
    return bags[index];
  }
};

int read_bag(const Strip &strip)
{
  const Bag &bag = strip.bag(0);
  return bag.value;
}

/* The const overload returns a reference, the non-const one a pointer. */
struct Mixed {
  Bag bags[2];
  const Bag &bag(int index) const
  {
    return bags[index];
  }
  Bag &bag(int index)
  {
    return bags[index];
  }
};

int read_mixed(Mixed &mixed)
{
  const Bag &bag = mixed.bag(0);
  return bag.value;
}
